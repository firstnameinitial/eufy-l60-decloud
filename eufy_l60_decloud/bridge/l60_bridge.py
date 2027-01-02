#!/usr/bin/env python3
"""
l60_bridge.py — bridge daemon: rooted Eufy RoboVac L60 -> Home Assistant.

Three jobs (M1):
  1. MRPT telemetry (TCP <vac>:6000) -> live-wire JSON over WebSocket
     (:8774), live-wire JSON frames consumed by map cards:
       {"type":"pose","src":"lio","x":m,"y":m,"yaw":rad}
       {"type":"lidar","n":n,"data":base64(n * 7B LE: int16 x_cm,y_cm,z_cm,u8 i)}
     (no "dock" frame — the L60 dock pose is unknown; cards tolerate that.)
  2. HA entities via MQTT discovery: sensor.l60_battery / _state / _fan /
     _error / _consumables (discovery prefix homeassistant/).
  3. Commands via MQTT l60/cmd/* -> Tuya LAN control (TCP 6668, proto 3.3):
       l60/cmd/start  -> DP152 "AggN"   l60/cmd/pause -> DP152 "AA=="
       l60/cmd/dock   -> DP152 "AggG"   l60/cmd/fan   -> DP158 <payload>
       l60/cmd/locate -> DP160 true, 4 s, false
     DP152 mode_ctrl values from the damacus/robovac T2267 map (base64 of the
     length-prefixed protobuf body). Only DP151/156/158/159/160/161/163 are
     readable locally in legacy Tuya mode; work_status/battery fall back to the MRPT
     stream (304 mode strings, 306 RobotState) when a DP is absent.

Config: config.env next to this file (KEY=VALUE), overridable by environment.
In legacy Tuya mode, localKey rotates on re-pair — if KEY_REFRESH_SCRIPT is set,
the bridge can invoke it on repeated auth failures and
publishes l60/key_alert=rotated so the operator knows to update config.env.

Runs dependency-free on the HA box's plain python3 (vendored tuya_mini /
mqtt_mini / ws_server). Supervised by l60_supervisor.sh;
logs to stdout. Debug: --once prints one frame of each MRPT type + a Tuya
status and exits; --selftest runs offline codec checks.
"""
import base64
import json
import math
import os
import queue
import re
import socket
import struct
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mrpt_lib
import l60_store
import everest_proto as EP
from mqtt_mini import MqttMini, MqttError
from tuya_mini import TuyaMini, TuyaError, TuyaAuthError
from ws_server import WSServer

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------------------
# config
# ---------------------------------------------------------------------------

DEFAULTS = {
    "L60_HOST": "",
    "L60_DEV_ID": "",
    "L60_LOCAL_KEY": "",                     # REQUIRED — rotates on re-pair!
    "MRPT_PORT": "6000",
    "TUYA_PORT": "6668",
    "EVEREST_MODE": "1",                     # 1 = direct everest_relay (:6669), replaces Tuya + systemApp + cloud_cli
    "EVEREST_PORT": "6669",
    "WWW_DIR": "/config/www/l60",
    "BAGS_DIR": "/share/l60/vac_bags",     # where native Everest clean recordings & historical .ebag JSONs live
    "WS_PORT": "8774",
    "WS_TOKEN": "",                          # if set, clients need ?token=...
    "MQTT_HOST": "127.0.0.1",
    "MQTT_PORT": "1883",
    "MQTT_USER": "mqtt",
    "MQTT_PASS": "",
    "MQTT_PREFIX": "l60",
    "DISCOVERY_PREFIX": "homeassistant",
    "TUYA_POLL_S": "15",
    "STATE_PUBLISH_S": "5",                  # min interval for MQTT state pushes
    "RECONNECT_S": "5",
    "PARK_AFTER_S": "120",                   # docked + idle + no live view this long -> close :6000 (0 = never)
    "PARK_SAMPLE_EVERY_S": "600",            # while parked: reconnect this often for a true battery level...
    "PARK_SAMPLE_S": "20",                   # ...and listen this long (longer than one TUYA_POLL_S)
    "FAILSAFE_IDLE_MIN": "60",               # idle OFF the dock this long -> send it home
    "FAILSAFE_LOW_BATT": "20",               # ...or only 5 min when the battery is at/below this
    "START_TIMEOUT_S": "45",                 # start/zone/room cmd still docked after this -> fault
    "BRIDGE_ERROR_TTL_S": "300",             # auto-clear synthetic bridge error so home-card retries unlock
    "KEY_REFRESH_SCRIPT": "",
}


def load_config():
    cfg = dict(DEFAULTS)
    path = os.path.join(HERE, "config.env")
    if os.path.exists(path):
        for line in open(path, encoding="utf-8"):
            line = line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            k, v = line.split("=", 1)
            cfg[k.strip()] = v.strip()
    for k in cfg:
        if os.environ.get(k):
            cfg[k] = os.environ[k]
    return cfg


def log(msg):
    print("%s l60: %s" % (time.strftime("%H:%M:%S"), msg), flush=True)


# ---------------------------------------------------------------------------
# shared state
# ---------------------------------------------------------------------------


class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.pose = None          # {"x","y","yaw","frame"} — map frame when the recording tail is up
        self.odom = None          # raw MRPT-306 pose (odometry frame, drifts)
        self.batt = None          # {"level","voltage","temp"}  level 0-100
        self.mode = None          # last 304 string list, e.g. ["MODE_IDLE"]
        self.errors = []          # last 303 strings
        self.dps = {}             # last Tuya DP_QUERY result
        self.tuya_ok = False
        self.mrpt_ok = False
        self.batt_t = 0.0         # last MRPT-306 battery frame (wall clock); preferred over DP163
        self.dp163_t = 0.0        # last time the device's own battery % (DP163) was seen
        self.batt_hist = []       # [(t, dp163 level)] last 20 min — charging = rising
        self.mode_str = None      # last published MRPT 304 state word
        self.derived = None       # last published derived state ("charging")
        self.parked = False       # :6000 closed on purpose (docked, nobody watching)
        self.motion_t = 0.0       # last motion command (wall clock) — unparks the stream
        self.pending_start = None # {"cmd": str, "t": float} — expecting undock after a clean command
        self.bridge_error = None  # {"code": str, "cmd": str, "t": float} — synthetic fault (e.g. silent abort)
        self.docked = None        # bool from Everest cmd=400 (ChargeState == 1); None when unknown

    def batt_fresh(self):
        """Is the MRPT/Everest battery level current? Call with the lock held."""
        return time.time() - self.batt_t < (900 if self.parked else 30)

    def snapshot(self):
        with self.lock:
            return {"pose": self.pose, "batt": self.batt, "mode": self.mode,
                    "errors": list(self.errors), "dps": dict(self.dps),
                    "tuya_ok": self.tuya_ok, "mrpt_ok": self.mrpt_ok,
                    "parked": self.parked}


STATE = State()
WS = None        # WSServer — set in main(); lets the tuya side park the vac glyph on the dock
# Default dock pose in the device map frame (metres). Never use MRPT-306 odometry as a dock pose.
DOCK_POSE_DEFAULT = {"x": 0.0, "y": 0.0, "yaw": 0.0}
TAIL = None      # l60_bagtail.BagTail — live map-frame pose + docked signal (set in main())


def map_dock():
    """Best map-frame dock pose: live recording > last decoded bag > default."""
    if TAIL is not None and TAIL.dock:
        x, y, th = TAIL.dock
        return {"x": x, "y": y, "yaw": th or 0.0}
    try:
        with open(os.path.join(os.environ.get("WWW_DIR", "/config/www/l60"), "vac_cleans.json")) as f:
            d = json.load(f).get("dock")
        if d and len(d) >= 2:
            return {"x": float(d[0]), "y": float(d[1]), "yaw": 0.0}
    except (OSError, ValueError, TypeError):
        pass
    return dict(DOCK_POSE_DEFAULT)


def is_map_pose(p):
    return bool(p) and str(p.get("frame", "")).startswith(("map", "everest-map"))


def is_docked():
    """Authoritative docked flag: Everest cmd=400 ChargeState > BagTail recording."""
    with STATE.lock:
        d = STATE.docked
    if d is not None:
        return d
    return TAIL.docked() if TAIL is not None else None
FAILSAFE = None  # l60_store.Failsafe — set in main()
STORE = None   # l60_store.Store — set in main() (faults journal, no-go set, link)

# mode_ctrl DP152 command values (damacus/robovac T2267 map; base64 of the
# length-prefixed protobuf ModeCtrlRequest body)
# ModeCtrlRequest (method field 1; auto_clean=3, spot_clean=6). start=auto_clean{clean_times:1}. The old start="AggN"/pause="AA==" were WRONG — AggN decodes to
# method 13 (PAUSE) and AA== to an empty body (method 0 / auto). Fixed + added spot/resume.
MODE_CTRL = {"start": "BBoCCAE=", "pause": "AggN", "resume": "AggO",
             "dock": "AggG", "spot": "BggDMgIIAQ==", "fast_map": "AggJ"}
FAN_LEVELS = ("Quiet", "Standard", "Turbo", "Max")
# Commands that make the vac MOVE: never queued while it is offline, never fired late.
MOTION = ("start", "pause", "resume", "stop", "dock", "spot", "fast_map", "room_clean", "goto", "zone_clean")
# Commands that must undock the vac when sent on the dock; staying docked past START_TIMEOUT_S raises a fault.
START_CMDS = ("start", "room_clean", "zone_clean", "goto", "spot")


# ---------------------------------------------------------------------------
# live-wire conversion
# ---------------------------------------------------------------------------


def lidar_to_wire(frame):
    """MRPT LidarScan360 -> live-wire lidar frame (body frame, cm int16, z=0)."""
    n = frame["n"]
    aperture = frame["aperture"]
    ranges, valid = frame["ranges"], frame["valid"]
    pts = bytearray()
    count = 0
    for i in range(n):
        if i >= len(valid) or not valid[i]:
            continue
        r = ranges[i]
        if not (0.0 < r <= frame["max_range"] + 0.5):
            continue
        a = -aperture / 2.0 + i * aperture / n
        x_cm = int(round(r * math.cos(a) * 100))
        y_cm = int(round(r * math.sin(a) * 100))
        if not (-32768 <= x_cm <= 32767 and -32768 <= y_cm <= 32767):
            continue
        pts += struct.pack("<hhhB", x_cm, y_cm, 0, 255)
        count += 1
    if not count:
        return None
    return {"type": "lidar", "n": count,
            "data": base64.b64encode(bytes(pts)).decode()}


def pose_to_wire(st):
    return {"type": "pose", "src": "lio",
            "x": round(st["x"], 4), "y": round(st["y"], 4),
            "yaw": round(st["yaw"], 5)}


# ---------------------------------------------------------------------------
# MQTT facade
# ---------------------------------------------------------------------------


class MqttLink:
    """Reconnecting MQTT wrapper; publishes drop (logged) while disconnected."""

    def __init__(self, cfg, cmd_handler):
        self.cfg = cfg
        self.cmd_handler = cmd_handler
        self.prefix = cfg["MQTT_PREFIX"]
        self.cli = None
        self.lock = threading.Lock()
        self.discovery_sent = False

    def run(self):
        backoff = float(self.cfg["RECONNECT_S"])
        while True:
            try:
                cli = MqttMini(self.cfg["MQTT_HOST"], int(self.cfg["MQTT_PORT"]),
                               user=self.cfg["MQTT_USER"] or None,
                               password=self.cfg["MQTT_PASS"] or None,
                               # Unique per-process client_id: a stale broker session or a
                               # second client sharing "l60-bridge" would make mosquitto kick
                               # the older connection on every reconnect (the ~5s flap). A
                               # unique id removes that whole failure class.
                               client_id="l60-bridge-%d" % os.getpid(),
                               lwt_topic=self.prefix + "/availability",
                               lwt_payload=b"offline")
                cli.on_message = self._on_message
                cli.connect()
                with self.lock:
                    self.cli = cli
                log("mqtt: connected %s:%s" % (self.cfg["MQTT_HOST"], self.cfg["MQTT_PORT"]))
                self.publish("availability", "online", retain=True)
                self.publish_discovery()
                cli.subscribe([self.prefix + "/cmd/#"])
                log("mqtt: discovery published, subscribed %s/cmd/#" % self.prefix)
                backoff = float(self.cfg["RECONNECT_S"])
                last_ping = time.monotonic()
                # reader loop with keepalive pings
                cli._sock.settimeout(1.0)
                while True:
                    try:
                        ptype, body = cli._read_packet()
                    except socket.timeout:
                        ptype = None
                    if ptype == 0x3 and cli.on_message:  # PUBLISH
                        cli._dispatch(body)
                    if time.monotonic() - last_ping > cli.keepalive / 2:
                        cli.ping()
                        last_ping = time.monotonic()
            except (OSError, MqttError) as e:
                log("mqtt: %s — retry in %.0fs" % (e, backoff))
            finally:
                with self.lock:
                    self.cli = None
                self.discovery_sent = False
            time.sleep(backoff)
            backoff = min(backoff * 2, 120)

    def publish(self, suffix, payload, retain=False):
        with self.lock:
            cli = self.cli
        if cli is None:
            return
        if isinstance(payload, (dict, list)):
            payload = json.dumps(payload, separators=(",", ":"))
        try:
            cli.publish(self.prefix + "/" + suffix, payload, retain=retain)
        except (OSError, MqttError) as e:
            log("mqtt: publish %s failed: %s" % (suffix, e))

    def _on_message(self, topic, payload):
        leaf = topic[len(self.prefix) + 5:]  # after "<prefix>/cmd/"
        self.cmd_handler(leaf, payload.decode("utf-8", "replace").strip())

    # -- HA discovery --------------------------------------------------------
    def publish_discovery(self):
        pfx, dpfx = self.prefix, self.cfg["DISCOVERY_PREFIX"]
        dev = {"identifiers": ["l60_bridge"], "name": "RoboVac L60",
               "manufacturer": "Eufy", "model": "RoboVac L60 (T2267)"}
        avail = {"topic": pfx + "/availability"}
        sensors = [
            ("l60_battery", "L60 Battery",
             {"state_topic": pfx + "/battery",
              "value_template": "{{ value_json.level }}",
              "json_attributes_topic": pfx + "/battery",
              "unit_of_measurement": "%", "device_class": "battery"}),
            ("l60_state", "L60 State",
             {"state_topic": pfx + "/state"}),
            ("l60_fan", "L60 Fan",
             {"state_topic": pfx + "/fan"}),
            ("l60_error", "L60 Error",
             {"state_topic": pfx + "/error",
              "value_template": "{{ value_json.error }}",
              "json_attributes_topic": pfx + "/error"}),
            ("l60_consumables", "L60 Consumables",
             {"state_topic": pfx + "/consumables",
              "value_template": "{{ value_json.state }}",
              "json_attributes_topic": pfx + "/consumables"}),
            ("l60_boostiq", "L60 BoostIQ",
             {"state_topic": pfx + "/boostiq"}),
            ("l60_volume", "L60 Volume",
             {"state_topic": pfx + "/volume"}),
            ("l60_decloud", "L60 Cloud blocked",
             {"state_topic": pfx + "/decloud"}),
        ]
        for obj_id, name, extra in sensors:
            cfg = dict(extra)
            cfg.update({"name": name, "unique_id": obj_id,
                        "availability": [avail], "device": dev})
            self._publish_abs("%s/sensor/%s/config" % (dpfx, obj_id), cfg, retain=True)
        # Device reachability (NOT the bridge LWT): off when neither MRPT nor Tuya has answered
        # for 3 min. Deliberately has no availability — it must stay readable while the vac is gone.
        self._publish_abs("%s/binary_sensor/l60_link/config" % dpfx, {
            "name": "L60 Link", "unique_id": "l60_link", "device": dev,
            "device_class": "connectivity", "state_topic": pfx + "/link",
            "value_template": "{{ 'ON' if value_json.state == 'online' else 'OFF' }}",
            "json_attributes_topic": pfx + "/link"}, retain=True)
        self._publish_abs("%s/sensor/l60_failsafe/config" % dpfx, {
            "name": "L60 Dock failsafe", "unique_id": "l60_failsafe", "device": dev,
            "state_topic": pfx + "/failsafe", "value_template": "{{ value_json.state }}",
            "json_attributes_topic": pfx + "/failsafe", "icon": "mdi:home-import-outline"}, retain=True)
        self.discovery_sent = True

    def _publish_abs(self, topic, payload, retain=False):
        with self.lock:
            cli = self.cli
        if cli is None:
            return
        try:
            cli.publish(topic, json.dumps(payload, separators=(",", ":")), retain=retain)
        except (OSError, MqttError) as e:
            log("mqtt: publish %s failed: %s" % (topic, e))


# ---------------------------------------------------------------------------
# Consumables protobuf decoder (DP168, legacy Tuya mode; EVEREST_MODE reads cmd=504/505 directly).
# ---------------------------------------------------------------------------

_CONSUMABLE_NAMES = {1: "side_brush", 2: "rolling_brush", 3: "filter_mesh",
                     4: "scrape", 5: "sensor", 6: "mop", 7: "dustbag"}


def _varint(buf, i):
    shift = result = 0
    while i < len(buf):
        b = buf[i]
        i += 1
        result |= (b & 0x7F) << shift
        if not (b & 0x80):
            return result, i
        shift += 7
    return result, i


def _pb_fields(buf):
    out, i = [], 0
    while i < len(buf):
        tag, i = _varint(buf, i)
        if tag == 0:
            break
        field, wire = tag >> 3, tag & 7
        if wire == 0:
            v, i = _varint(buf, i)
            out.append((field, v))
        elif wire == 2:
            ln, i = _varint(buf, i)
            out.append((field, buf[i:i + ln]))
            i += ln
        elif wire == 5:
            out.append((field, buf[i:i + 4]))
            i += 4
        elif wire == 1:
            out.append((field, buf[i:i + 8]))
            i += 8
        else:
            break
    return out


# --- minimal protobuf ENCODER (mirrors _pb_fields) for building ModeCtrlRequest
# DP152 room/zone/goto payloads. Verified: start-auto = pe_lenprefix(field_bytes(3,
# field_varint(1,1))) == 04 1a 02 08 01 == BBoCCAE= (the LIVE-verified undock payload).
def _pb_varint(n):
    out = bytearray()
    while True:
        b = n & 0x7f
        n >>= 7
        out.append(b | 0x80 if n else b)
        if not n:
            return bytes(out)


def _pb_tag(field, wire):
    return _pb_varint((field << 3) | wire)


def _pb_fv(field, val):          # varint field
    return _pb_tag(field, 0) + _pb_varint(int(val))


def _pb_fb(field, data):         # length-delimited field (message/bytes)
    return _pb_tag(field, 2) + _pb_varint(len(data)) + data


def _pb_lenprefix(body):         # DP152 values are length-prefixed protobuf bodies
    return _pb_varint(len(body)) + body


def mode_ctrl_rooms(room_ids, map_id=0):
    # ModeCtrlRequest{ method(1)=1(START_SELECT_ROOMS_CLEAN),
    #                  select_rooms_clean(4)={ rooms(1)[]{id(1),order(2)}, map_id(3) } }
    inner = b"".join(_pb_fb(1, _pb_fv(1, rid) + _pb_fv(2, i + 1))
                     for i, rid in enumerate(room_ids))
    inner += _pb_fv(3, map_id)
    body = _pb_fv(1, 1) + _pb_fb(4, inner)
    return base64.b64encode(_pb_lenprefix(body)).decode()


def _pb_zz(n):                   # sint32 zigzag
    n = int(n)
    return (n << 1) if n >= 0 else ((-n) << 1) - 1


def _pb_fvo(field, val):         # varint field, proto3-style: default (0) omitted
    return _pb_fv(field, val) if int(val) else b""


def _pb_point_cm(x_m, y_m):
    # proto.cloud.Point { sint32 x = 1; sint32 y = 2; } — CENTIMETRES, device map frame
    # (the same frame/units as DP170 no-go points, LIVE-confirmed; the old goto used mm = 10x).
    return (_pb_fvo(1, _pb_zz(int(round(x_m * 100)))) +
            _pb_fvo(2, _pb_zz(int(round(y_m * 100)))))


# Schema: proto/cloud/control.proto (Point coordinates in cm, device map frame). The earlier goto encoder had map_id on field 3 (that is
# clean_times), mm units and unsigned (non-zigzag) coordinates — all three wrong.
#   Goto { Point destination=1; Type type=2 (DESTINATION=0, SPOT=1, AUTO=2);
#          uint32 clean_times=3; uint32 map_id=4; uint32 releases=5 }
#   SelectZonesClean { repeated Zone zones=1 {Quadrangle quadrangle=1; uint32 clean_times=2};
#                      uint32 map_id=2; uint32 releases=3 }
GOTO_TYPES = {"destination": 0, "spot": 1, "auto": 2}


def mode_ctrl_goto(x_m, y_m, map_id=1, gtype=0, clean_times=0):
    # ModeCtrlRequest{ method(1)=4 START_GOTO_CLEAN, go_to(7)=Goto }. Schema-correct, and cloud_cli
    # parses it (logs "go_to dest"), but the L60 app-service has NO handler for method 4 — kept for
    # reference / other firmware only; l60/cmd/goto sends a small zone instead.
    inner = (_pb_fb(1, _pb_point_cm(x_m, y_m)) + _pb_fvo(2, gtype) +
             _pb_fvo(3, clean_times) + _pb_fvo(4, map_id))
    body = _pb_fv(1, 4) + _pb_fb(7, inner)
    return base64.b64encode(_pb_lenprefix(body)).decode()


def zone_quad(x_m, y_m, w_m, h_m, rot_deg=0.0):
    """Centre/size(/rotation) rect -> 4 corners (map metres), counter-clockwise from the
    (-w/2,-h/2) corner — matching the DP170/cmd=72 no-go quad corner order."""
    hw, hh = w_m / 2.0, h_m / 2.0
    c, s = math.cos(math.radians(rot_deg)), math.sin(math.radians(rot_deg))
    return [(x_m + dx * c - dy * s, y_m + dx * s + dy * c)
            for dx, dy in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh))]


def mode_ctrl_zone(quads, map_id=1, clean_times=1):
    # ModeCtrlRequest{ method(1)=2 START_SELECT_ZONES_CLEAN, select_zones_clean(5)=SelectZonesClean }
    zones = b""
    for q in quads:
        quad = b"".join(_pb_fb(i + 1, _pb_point_cm(px, py)) for i, (px, py) in enumerate(q))
        zones += _pb_fb(1, _pb_fb(1, quad) + _pb_fvo(2, clean_times))
    inner = zones + _pb_fvo(2, map_id)
    body = _pb_fv(1, 2) + _pb_fb(5, inner)
    return base64.b64encode(_pb_lenprefix(body)).decode()


def goto_spec_quad(spec):
    """l60/cmd/goto payload -> the small zone (default 0.6 m square) that stands in for go-to."""
    size = float(spec.get("size", 0.6) or 0.6)
    size = max(0.5, min(1.5, size))
    return zone_spec_quad({"x": spec["x"], "y": spec["y"], "w": size, "h": size, "times": 1,
                           "map_id": spec.get("map_id", 1)})


def zone_spec_quad(spec):
    """Validate an l60/cmd/zone_clean payload -> (quad, times, map_id). Raises ValueError."""
    x, y = float(spec["x"]), float(spec["y"])
    w, h = float(spec.get("w", 1.5)), float(spec.get("h", 1.5))
    rot = float(spec.get("rot", 0) or 0)
    times = int(spec.get("times", 1) or 1)
    if not all(math.isfinite(v) for v in (x, y, w, h, rot)):
        raise ValueError("non-finite zone")
    if abs(x) > 100 or abs(y) > 100:
        raise ValueError("zone centre off the map (%.1f, %.1f)" % (x, y))
    if not (0.3 <= w <= 12 and 0.3 <= h <= 12):
        raise ValueError("zone size %.2fx%.2f m out of range (0.3..12)" % (w, h))
    if not 1 <= times <= 3:
        raise ValueError("times %d out of range (1..3)" % times)
    return zone_quad(x, y, w, h, rot), times, int(spec.get("map_id", 1))


def decode_consumables(raw):
    """raw: DP168 bytes (length-prefixed protobuf) -> {name: {...}} or None."""
    if len(raw) > 1 and raw[0] == len(raw) - 1:
        raw = raw[1:]
    try:
        out = {}
        for field, val in _pb_fields(raw):
            name = _CONSUMABLE_NAMES.get(field, "field%d" % field)
            if isinstance(val, bytes):
                sub = {}
                for sf, sv in _pb_fields(val):
                    # nested wire-2 fields decode to bytes -> not JSON-serializable; hex them.
                    if isinstance(sv, (bytes, bytearray)):
                        sv = sv.hex()
                    sub[{1: "last_time", 2: "runtime"}.get(sf, "f%d" % sf)] = sv
                out[name] = sub
            else:
                out[name] = val
        return out or None
    except Exception:
        return None


# ---------------------------------------------------------------------------
# Tuya side
# ---------------------------------------------------------------------------


class TuyaSide:
    def __init__(self, cfg, mqtt):
        self.cfg = cfg
        self.mqtt = mqtt
        self.cmds = queue.Queue()
        self.auth_fails = 0
        self.refresh_tried = False
        self.decloud_next = 0.0   # de-cloud: enforce log_sw=false (no Eufy log upload)
        self.query_refused = False  # DP_QUERY refused after a cloudless boot (commands still work)

    def _client(self):
        return TuyaMini(self.cfg["L60_DEV_ID"], self.cfg["L60_HOST"],
                        self.cfg["L60_LOCAL_KEY"],
                        port=int(self.cfg["TUYA_PORT"]))

    def run(self):
        backoff = float(self.cfg["RECONNECT_S"])
        poll = float(self.cfg["TUYA_POLL_S"])
        cli = None
        while True:
            if cli is None:
                if not self.cfg["L60_LOCAL_KEY"]:
                    log("tuya: L60_LOCAL_KEY not set — control channel disabled")
                    time.sleep(60)
                    continue
                try:
                    cli = self._client()
                    cli.connect()
                    log("tuya: connected %s:%s (aes backend %s)"
                        % (self.cfg["L60_HOST"], self.cfg["TUYA_PORT"],
                           __import__("tuya_mini").backend()))
                except (OSError, TuyaError) as e:
                    log("tuya: connect failed: %s — retry in %.0fs" % (e, backoff))
                    cli = None
                    time.sleep(backoff)
                    backoff = min(backoff * 2, 120)
                    continue
            try:
                # drain pending commands first (locate beep etc.)
                try:
                    while True:
                        action, payload, t0 = self.cmds.get_nowait()
                        if not self._stale(action, t0):
                            self._exec(cli, action, payload)
                except queue.Empty:
                    pass
                try:
                    st = cli.status()
                    if self.query_refused:
                        log("tuya: status query answered again")
                    self.query_refused = False
                except TuyaError as e:
                    #
                    # ("json obj data unvalid") but still executes commands on the same session. Keep the
                    # session for commands, prove it alive with a heartbeat, keep the last known DPs;
                    # battery/charging/pose come from the MRPT stream.
                    if "data unvalid" not in str(e):
                        raise
                    if not self.query_refused:
                        log("tuya: status query refused (vacuum booted without cloud) - commands only, state from MRPT")
                    self.query_refused = True
                    cli.heartbeat()
                    st = None
                dps = st.get("dps", {}) if isinstance(st, dict) else {}
                with STATE.lock:
                    if st is not None:
                        STATE.dps = dps
                    else:
                        dps = dict(STATE.dps)
                    STATE.tuya_ok = True
                self.auth_fails = 0
                self.refresh_tried = False
                if STORE is not None:
                    STORE.refresh_hotspots()          # new vac_hotspots.json from l60_bag.py
                    if STORE.needs_push():
                        self._nogo_push(cli)     # zones / profile changed (or changed while the vac was away)
                backoff = float(self.cfg["RECONNECT_S"])  # reset only on a working session
                # A transient MQTT broker disconnect (the recurring "broker closed
                # connection" flap) must NOT kill the tuya thread — commands go to the
                # DEVICE, not the broker, so keep processing them through a publish miss.
                try:
                    self._publish_dps(dps)
                except Exception as e:   # noqa: BLE001 — NOTHING in publish may kill the tuya thread (broker flap OR a serialization bug like DP168 bytes)
                    log("tuya: publish skipped — %s" % e)
                # DE-CLOUD NOTE: DP166 log_sw and /userdata/debug_mode are firmware-COUPLED
                # — writing log_sw=false clears debug_mode, which drops the local MRPT :6000
                # stream. So we do NOT toggle log_sw here; de-cloud is enforced at the network
                # layer (block pdclog-*.eufylife.com uploads) so the local stream stays up.
                # sleep in small slices so commands aren't delayed a whole poll
                deadline = time.monotonic() + poll
                while time.monotonic() < deadline:
                    try:
                        action, payload, t0 = self.cmds.get(timeout=1.0)
                        if not self._stale(action, t0):
                            self._exec(cli, action, payload)
                        deadline = time.monotonic() + poll * 0.2
                    except queue.Empty:
                        pass
            except TuyaAuthError as e:
                log("tuya: auth/decrypt failure: %s — backoff %.0fs" % (e, backoff))
                cli.close()
                cli = None
                with STATE.lock:
                    STATE.tuya_ok = False
                self.auth_fails += 1
                if self.auth_fails >= 3:
                    self._try_key_refresh()
                time.sleep(backoff)
                backoff = min(backoff * 2, 120)
            except (OSError, TuyaError) as e:
                log("tuya: %s — reconnecting" % e)
                cli.close()
                cli = None
                with STATE.lock:
                    STATE.tuya_ok = False
                time.sleep(backoff)
                backoff = min(backoff * 2, 120)

    def _written(self, dp, value, topic, shown=None):
        """Cache and publish an accepted setting while DP_QUERY is unavailable.
        else reports it, so remember it and publish it; a later working query overwrites both."""
        with STATE.lock:
            STATE.dps[dp] = value
        try:
            self.mqtt.publish(topic, str(value if shown is None else shown), retain=True)
        except Exception as e:  # noqa: BLE001
            log("tuya: publish %s skipped - %s" % (topic, e))

    def _arm_start_watch(self, action):
        """Expect the vac to leave the dock after a start/room/zone/goto/spot command."""
        now = time.time()
        clear_err = False
        with STATE.lock:
            if STATE.bridge_error is not None:
                STATE.bridge_error = None
                clear_err = True
            # Only arm when we are docked (or don't know yet) so mid-clean redirects don't false-fire.
            if TAIL is None or TAIL.docked() is not False:
                STATE.pending_start = {"cmd": action, "t": now}
        if clear_err:
            self.mqtt.publish("error", {"error": "EXCEPTION_NONE", "all": ["EXCEPTION_NONE"]}, retain=True)

    def _clear_start_watch(self, clear_err=False):
        did_clear = False
        with STATE.lock:
            STATE.pending_start = None
            if clear_err and STATE.bridge_error is not None:
                STATE.bridge_error = None
                did_clear = True
        if did_clear:
            self.mqtt.publish("error", {"error": "EXCEPTION_NONE", "all": ["EXCEPTION_NONE"]}, retain=True)

    def _exec(self, cli, action, payload):
        try:
            if action in MODE_CTRL:
                cli.set_dps({"152": MODE_CTRL[action]})
                log("tuya: mode_ctrl %s (%s)" % (action, MODE_CTRL[action]))
                if action in START_CMDS:
                    self._arm_start_watch(action)
                elif action in ("pause", "dock"):
                    self._clear_start_watch(clear_err=(action == "dock"))
                # The L60 never REPORTS a paused state (MRPT 304 stays e.g. "global_mopping", the
                # recording only logs a "pause via app" event — seen, so the bridge
                # derives it from its own command: "paused" until the next start/resume/dock or a
                # real mode change. A start after a pause is logged by the device as "resume via app".
                with STATE.lock:
                    STATE.derived = "paused" if action == "pause" else None
                    mode_str = STATE.mode_str
                if action == "pause":
                    self.mqtt.publish("state", "paused", retain=True)
                elif mode_str:
                    self.mqtt.publish("state", mode_str, retain=True)
            elif action == "fan":
                level = payload.strip()
                if level not in FAN_LEVELS:
                    log("tuya: ignoring unknown fan level %r (want one of %s)"
                        % (level, FAN_LEVELS))
                    return
                cli.set_dps({"158": level})
                log("tuya: fan -> %s" % level)
                self._written("158", level, "fan")
            elif action == "locate":
                cli.set_dps({"160": True})
                time.sleep(4)
                cli.set_dps({"160": False})
                log("tuya: locate beep done")
            elif action == "boostiq":
                # DP159: carpet auto-boost (LAN-verified bool)
                on = payload.strip().lower() in ("1", "true", "on", "yes")
                cli.set_dps({"159": on})
                log("tuya: boostiq -> %s" % on)
                self._written("159", on, "boostiq", "on" if on else "off")
            elif action == "volume":
                # DP161: voice volume 0-100 (LAN-verified int)
                try:
                    vol = max(0, min(100, int(float(payload.strip()))))
                except ValueError:
                    log("tuya: bad volume payload %r" % payload)
                    return
                cli.set_dps({"161": vol})
                log("tuya: volume -> %s" % vol)
                self._written("161", vol, "volume")
            elif action == "decloud_tuya":
                # Toggle the FULL vac de-cloud (block the Tuya cloud MQTT :8883 too). Logs
                # (pdclog) are ALWAYS blocked by the on-device decloud daemon; this is the
                # optional full cut, applied via SSH using l60_ssh.py.
                self._decloud_tuya(payload.strip().lower() in ("1", "true", "on", "yes"))
            elif action == "room_clean":
                # payload: JSON {"rooms":[1,2,...], "map_id":0} -> DP152 select_rooms_clean
                spec = json.loads(payload); rooms = spec.get("rooms") or []
                if not rooms:
                    log("tuya: room_clean with no rooms"); return
                val = mode_ctrl_rooms(rooms, int(spec.get("map_id", 0)))
                cli.set_dps({"152": val})
                self._arm_start_watch("room_clean")
                log("tuya: room_clean rooms=%s -> %s" % (rooms, val))
            elif action == "goto":
                # payload: JSON {"x":<m>, "y":<m>, "map_id":1[, "size":0.6]}
                # L60 firmware ignores DP152 START_GOTO_CLEAN; emulate go-to with a small 1-pass zone clean.
                spec = json.loads(payload)
                try:
                    quad, _t, map_id = goto_spec_quad(spec)
                except (KeyError, ValueError, TypeError) as e:
                    log("tuya: goto rejected — %s (%r)" % (e, spec)); return
                val = mode_ctrl_zone([quad], map_id, 1)
                cli.set_dps({"152": val})
                self._arm_start_watch("goto")
                with STATE.lock:
                    STATE.derived = None
                log("tuya: goto (%.2f,%.2f) as %.1f m zone -> %s" % (
                    float(spec["x"]), float(spec["y"]), abs(quad[1][0] - quad[0][0]), val))
            elif action == "zone_clean":
                # payload: JSON {"x","y" (centre, map m), "w","h" (m), "rot" (deg, optional),
                #                "times":1, "map_id":1} -> DP152 START_SELECT_ZONES_CLEAN, one zone
                spec = json.loads(payload)
                try:
                    quad, times, map_id = zone_spec_quad(spec)
                except (KeyError, ValueError, TypeError) as e:
                    log("tuya: zone_clean rejected — %s (%r)" % (e, spec)); return
                val = mode_ctrl_zone([quad], map_id, times)
                cli.set_dps({"152": val})
                self._arm_start_watch("zone_clean")
                with STATE.lock:
                    STATE.derived = None
                log("tuya: zone_clean %s x%d -> %s" % (
                    [(round(px, 2), round(py, 2)) for px, py in quad], times, val))
            elif action == "map_edit":
                # DP170 map_edit — merge/divide/rename rooms, no-go zones. Body built by the
                # RE'd, round-trip-validated encoder (l60_map_edit.py; schema from systemApp's own
                # FileDescriptorProto). DRY-RUN BY DEFAULT: without execute:true nothing is sent to
                # the device — the built DP170 value is published to l60/map_edit/preview so it can
                # be inspected before execution.
                try:
                    import l60_map_edit as ME  # sits next to this file on the box
                    spec = json.loads(payload)
                    op = spec["op"]
                    mid = int(spec.get("map_id", 1)); seq = int(spec.get("seq", 1))
                    base = spec.get("room_base", "dp")   # ids as in vacuum_map.json (DP 1..N), sent as-is
                    # common.Point is in centimetres (map frame) on this firmware.
                    cm = lambda v: int(round(float(v) * 100))
                    if op == "rename":
                        val = ME.build_rename(int(spec["room"]), str(spec.get("name", "Room")),
                                              mid, seq, base, spec.get("floor"), spec.get("scene"))
                    elif op == "merge":
                        val = ME.build_merge([int(r) for r in spec["rooms"]], mid, seq, base)
                    elif op == "divide":
                        pts = [(cm(x), cm(y)) for x, y in spec["points"]]
                        val = ME.build_divide(int(spec["room"]), pts, mid, seq, base)
                    elif op == "reset":
                        val = ME.build_reset_rooms(mid, seq)
                    elif op == "nogo":
                        # spec: forbidden:[[ [x,y]*4 ]], walls:[[ [x,y],[x,y] ]], ban_mop:[...]  (metres)
                        conv = lambda ring: [(cm(x), cm(y)) for x, y in ring]
                        val = ME.build_restricted(
                            virtual_walls=[(conv([w[0]])[0], conv([w[1]])[0]) for w in spec.get("walls", [])],
                            forbidden_zones=[conv(q) for q in spec.get("forbidden", [])],
                            ban_mop_zones=[conv(q) for q in spec.get("ban_mop", [])],
                            map_id=mid, seq=seq)
                    elif op == "clearnogo":
                        val = ME.build_restricted(map_id=mid, seq=seq)
                    else:
                        log("tuya: map_edit unknown op %r" % op); return
                    if spec.get("execute") is True:
                        cli.set_dps({"170": val})
                        # Room-table edits (rename/merge/divide/reset) need a MAP_SAVE (DP172
                        # method 5) or the algo engine's re-parse reverts them — LIVE-CONFIRMED
                        #
                        saved = False
                        if op in ("rename", "merge", "divide", "reset") and spec.get("save") is not False:
                            time.sleep(2)
                            cli.set_dps({"172": ME.build_map_save(seq)})
                            saved = True
                        log("tuya: map_edit %s EXECUTED (DP170=%s)%s" % (op, val, " +MAP_SAVE" if saved else ""))
                        self.mqtt.publish("map_edit/result", {"op": op, "sent": val, "saved": saved}, retain=False)
                        # Rooms changed -> re-render once the DEVICE has actually rewritten its
                        # room table.
                        # re-segmented/saved, so the UI would otherwise show pre-edit or half-updated rooms.)
                        # l60_map_refresh --wait-change polls the device's plan + scheme files (SCP,
                        # never :6000) until they differ from the last render, then draws the
                        # device's own room outlines; --edit-ref is echoed into vacuum_map.json so
                        # the map card knows when this edit's map is ready.
                        if op in ("rename", "merge", "divide", "reset"):
                            ref = str(spec.get("req", "")) or str(int(time.time() * 1000))

                            def _refresh_after_edit(ref=ref, op=op):
                                d = os.environ.get("L60_DIR", HERE)
                                try:
                                    r = subprocess.run([sys.executable, os.path.join(HERE, "l60_map_refresh.py"),
                                                        "--wait-change", "90", "--edit-ref", ref, "--edit-op", op, "--v3"],
                                                       env=dict(os.environ, L60_DIR=d), timeout=180,
                                                       capture_output=True, text=True)
                                    tail = (r.stdout or r.stderr or "").strip().splitlines()[-2:]
                                    log("map_edit: vacuum_map refreshed (%s) %s" % (op, " | ".join(tail)))
                                    self.mqtt.publish("map_edit/refreshed", {"ref": ref, "op": op, "ts": int(time.time())}, retain=False)
                                except Exception as e:  # noqa: BLE001
                                    log("map_edit: refresh failed: %s" % e)
                            threading.Thread(target=_refresh_after_edit, daemon=True).start()
                    else:
                        log("tuya: map_edit %s DRY-RUN (DP170 would be %s)" % (op, val))
                        self.mqtt.publish("map_edit/preview", {"op": op, "dp": "170", "value": val}, retain=False)
                except Exception as e:  # noqa: BLE001 — never kill the tuya thread on a bad payload
                    log("tuya: map_edit bad payload %r: %s" % (payload, e))
            elif action == "failsafe":
                on = payload.strip().lower() in ("1", "true", "on", "yes")
                FAILSAFE.enabled = on
                STORE.link["failsafe_enabled"] = on
                log("failsafe -> %s" % ("ON" if on else "OFF"))
            elif action in ("nogo_add", "nogo_remove", "nogo_clear", "nogo_sync", "fault_dismiss",
                            "nogo_profile", "hotspot_avoid", "hotspot_add", "hotspot_remove", "hotspot_quad"):
                self._nogo_cmd(cli, action, payload)
            elif action == "set_dp":
                # Generic gated DP-write passthrough — the live per-DP VERIFICATION
                # tool for the advanced protobuf commands (152 room/zone/spot/goto,
                # 157 DND, 164 schedule, 170 no-go, 176 child-lock, 155 RC). These DPs
                # are NOT LAN-readable, so confirm the effect via MRPT :6000 / the app.
                # Manual debug helper (publish to l60/cmd/set_dp); every write is logged.
                # Payload: JSON {"dp":"152","value":"BBoCCAE=","type":"raw|int|bool|str"}
                try:
                    spec = json.loads(payload)
                    dp = str(spec["dp"]); val = spec["value"]; typ = spec.get("type", "raw")
                    if typ == "int":
                        val = int(val)
                    elif typ == "bool":
                        val = str(val).strip().lower() in ("1", "true", "on", "yes")
                    elif typ == "str":
                        val = str(val)
                    # "raw" -> pass the base64 string through unchanged (same as MODE_CTRL)
                    cli.set_dps({dp: val})
                    log("tuya: set_dp %s=%r (type=%s) [UNVERIFIED — confirm via MRPT/app]" % (dp, val, typ))
                except (ValueError, KeyError, TypeError) as e:
                    log("tuya: set_dp bad payload %r: %s" % (payload, e))
            else:
                log("tuya: unknown command %r" % action)
        except (OSError, TuyaError) as e:
            log("tuya: command %s failed: %s" % (action, e))
            raise

    # ---- canonical no-go set (l60_store) --------------------------------------------------
    # DP170 SET_RESTRICTED_ZONES replaces the WHOLE set, so every change re-sends every zone.
    # Store first, device second: a change made while the vac is offline stays `pending` and is
    # pushed by run() on the next working Tuya session.
    #   nogo_add    {"x":m,"y":m,"size":1.0,"label":"..","src":"fault:<id>"}  or  {"quad":[[x,y]*4],...}
    #   nogo_remove {"id":"z..."}   nogo_clear {}   nogo_sync {}   fault_dismiss {"id":"f..."}
    #   nogo_profile away|home (HA presence automation)   hotspot_avoid {"id":"hs..","on":true}
    # The profile adds/removes the hotspot ("away-only") layer; a push happens only when the
    # effective set differs from what the device last got (or it is pending).
    def _nogo_cmd(self, cli, action, payload):
        try:
            spec = json.loads(payload) if payload and payload.strip().startswith("{") else {}
            if action == "hotspot_quad":
                # {"id":"hs..|mh..","quad":[[x,y]*4]} map metres: user moved/resized a spot's box
                if not STORE.hotspot_quad(str(spec.get("id", "")), l60_store.clean_quad(spec.get("quad"))):
                    log("nogo: hotspot_quad - no spot %r" % spec.get("id"))
                if STORE.needs_push():
                    self._nogo_push(cli)
                else:
                    self.mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
                return
            if action in ("hotspot_add", "hotspot_remove"):
                # user-marked problem spot (no device error there, so the recordings never
                # produce a hotspot). {"x","y"} map metres, or {"here":true} = live map pose.
                if action == "hotspot_add":
                    if spec.get("here"):
                        with STATE.lock:
                            p = dict(STATE.pose or {})
                        if not is_map_pose(p):
                            log("nogo: hotspot_add here — no map-frame pose right now, not added")
                            self.mqtt.publish("cmd_result", {"cmd": action, "ok": False, "why": "no_pose"}, retain=False)
                            return
                        x, y = float(p["x"]), float(p["y"])
                    else:
                        x, y = float(spec["x"]), float(spec["y"])
                    if not (math.isfinite(x) and math.isfinite(y)) or abs(x) > 100 or abs(y) > 100:
                        log("nogo: hotspot_add rejected — bad point %r" % spec); return
                    hid = STORE.manual_add(x, y, spec.get("radius", 0.6), spec.get("label", ""),
                                           bool(spec.get("avoid", True)),
                                           l60_store.clean_quad(spec["quad"]) if spec.get("quad") else None)
                    log("nogo: manual hotspot %s at (%.2f,%.2f) r=%s" % (hid, x, y, spec.get("radius", 0.6)))
                else:
                    ok = STORE.hotspot_remove(str(spec.get("id", "")))
                    log("nogo: hotspot %s removed=%s" % (spec.get("id"), ok))
                    if not ok:
                        self.mqtt.publish("cmd_result", {"cmd": action, "ok": False, "why": "unknown_hotspot"}, retain=False)
                        self.mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
                        return
                if not STORE.needs_push():
                    self.mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
                    return
                self._nogo_push(cli)
                return
            if action in ("nogo_profile", "hotspot_avoid"):
                if action == "nogo_profile":
                    prof = spec.get("profile") if spec else payload
                    if STORE.set_profile(prof or "home"):
                        log("nogo: profile -> %s" % STORE.nogo.get("profile"))
                else:
                    STORE.hotspot_avoid(str(spec.get("id", "")), bool(spec.get("on", True)))
                    log("nogo: hotspot %s avoid=%s" % (spec.get("id"), bool(spec.get("on", True))))
                STORE.refresh_hotspots()
                if not STORE.needs_push():
                    self.mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
                    return
                self._nogo_push(cli)
                return
            if action == "nogo_add":
                quad = spec.get("quad") or l60_store.square(float(spec["x"]), float(spec["y"]),
                                                            max(0.3, min(3.0, float(spec.get("size", 1.0)))))
                z = STORE.nogo_add(quad, str(spec.get("label", ""))[:40], str(spec.get("src", "manual"))[:40])
                log("nogo: added %s (%s)" % (z["id"], z["src"]))
            elif action == "nogo_remove":
                if not STORE.nogo_remove(str(spec.get("id", ""))):
                    log("nogo: remove — no zone %r" % spec.get("id"))
                    return
            elif action == "nogo_clear":
                STORE.nogo_clear()
            elif action == "fault_dismiss":
                STORE.dismiss_fault(str(spec.get("id", "")))
                self._clear_start_watch(clear_err=True)
                self.mqtt.publish("faults/changed", str(int(time.time())), retain=False)
                return
            self._nogo_push(cli)
        except (OSError, TuyaError):
            raise
        except Exception as e:  # noqa: BLE001 — never kill the tuya thread on a bad payload
            log("nogo: bad %s payload %r: %s" % (action, payload, e))

    def _nogo_push(self, cli):
        import l60_map_edit as ME
        zones, sig, walls, map_id = STORE.push_snapshot()   # permanent (+ hotspot layer when away)
        cm = lambda v: int(round(float(v) * 100))       # common.Point = centimetres (LIVE-confirmed)
        val = ME.build_restricted(
            virtual_walls=[((cm(w[0][0]), cm(w[0][1])), (cm(w[1][0]), cm(w[1][1]))) for w in walls],
            forbidden_zones=[[(cm(x), cm(y)) for x, y in z["quad"]] for z in zones],
            map_id=map_id, seq=int(time.time()) & 0xFFFF)
        try:
            cli.set_dps({"170": val})
        except (OSError, TuyaError) as e:
            STORE.nogo_mark(False)
            self.mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
            log("nogo: push deferred (%s) — kept pending" % e)
            raise
        STORE.nogo_mark(True, sig)
        self.mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
        log("nogo: pushed %d zone(s) to DP170 (profile %s)" % (len(zones), STORE.nogo.get("profile")))

    def _refresh_map(self):
        # Regenerate vacuum_map.{png,json} from the LIVE room set after an edit. Small delay so the
        # device has persisted the change. l60_map_refresh sources the occupancy grid
        # from the device's own /userdata/log/scheme_data.info1 file over SCP — not :6000 — so this
        # subprocess never contends with mrpt_loop's stream for the single-client slot; its cached
        # grid (/tmp/l60_last_grid.pkl, written above) is only the fallback if that pull fails.
        try:
            time.sleep(3)
            d = os.environ.get("L60_DIR", HERE)
            subprocess.run([sys.executable, os.path.join(HERE, "l60_map_refresh.py"), "--v3"],   # v3 vector floor-plan renderer
                           env=dict(os.environ, L60_DIR=d), timeout=90, capture_output=True)
            self.mqtt.publish("map_edit/refreshed", str(int(time.time())), retain=False)
            log("map_edit: vacuum_map refreshed")
        except Exception as e:  # noqa: BLE001
            log("map_edit: refresh failed: %s" % e)

    def _decloud_tuya(self, block):
        # Route-layer WAN blackhole via l60_ssh.py (mirrors device/decloud.sh).
        # Uses eight non-zero prefixes (avoiding 0.0.0.0/1 which confuses CNetCheckControl).
        halves = "1.0.0.0/8 2.0.0.0/7 4.0.0.0/6 8.0.0.0/5 16.0.0.0/4 32.0.0.0/3 64.0.0.0/2 128.0.0.0/1"
        if block:
            rc = "touch /userdata/decloud_tuya; for n in %s; do ip route add blackhole $n 2>/dev/null; done" % halves
        else:
            rc = "rm -f /userdata/decloud_tuya; for n in %s; do ip route del blackhole $n 2>/dev/null; done" % halves
        rc += "; ip route del blackhole 0.0.0.0/1 2>/dev/null; echo halves=$(ip route | grep -cE 'blackhole (1\\.0\\.0\\.0/8|[0-9]+\\.0\\.0\\.0/[1-7])( |$)')"
        here = os.path.dirname(os.path.abspath(__file__))
        try:
            r = subprocess.run([sys.executable, os.path.join(here, "l60_ssh.py"), rc],
                               timeout=45, capture_output=True, text=True)
            ok = ("halves=%d" % (8 if block else 0)) in (r.stdout + r.stderr)
        except Exception as e:  # noqa: BLE001
            log("decloud_tuya ssh failed: %s" % e)
            ok = False
        if not ok:
            log("decloud_tuya: the vacuum did not confirm, state left as it was")
            return
        log("decloud_tuya -> %s" % ("BLOCKED (full de-cloud)" if block else "allowed (router rule still applies)"))
        try:
            self.mqtt.publish("decloud", "on" if block else "off", retain=True)
        except Exception:
            pass

    def _publish_dps(self, dps):
        if "158" in dps:
            self.mqtt.publish("fan", str(dps["158"]), retain=True)
        batt = None
        if "163" in dps:
            try:
                batt = {"level": int(dps["163"]), "src": "dp163"}
                now = time.time()
                with STATE.lock:
                    STATE.dp163_t = now
                    # Charging detection prefers live MRPT telemetry over DP163
                    eff = round(STATE.batt["level"] * 100) if (STATE.batt and STATE.batt_fresh()) else batt["level"]
                    STATE.batt_hist = [(t, b) for t, b in STATE.batt_hist if now - t < 1200] + [(now, eff)]
            except (TypeError, ValueError):
                pass
        if "163" not in dps:
            # no DPs (status query refused after a cloudless boot): the charging test runs on MRPT alone
            now = time.time()
            with STATE.lock:
                if STATE.batt and STATE.batt_fresh():
                    STATE.batt_hist = [(t, b) for t, b in STATE.batt_hist if now - t < 1200] + [(now, round(STATE.batt["level"] * 100))]
        with STATE.lock:
            stale163 = time.time() - STATE.dp163_t > 120
        if batt is None and stale163:
            with STATE.lock:
                b = STATE.batt
            if b:
                batt = {"level": round(b["level"] * 100),
                        "voltage": round(b["voltage"], 2),
                        "temp": round(b["temp"], 1), "src": "mrpt306"}
        # DP163 can stick at 100% during a clean;
        # so the robot's own MRPT-306 telemetry wins while it is fresh; DP163 is the fallback.
        with STATE.lock:
            mrpt_fresh = STATE.batt_fresh()
        if batt and not (mrpt_fresh and batt.get("src") == "dp163"):
            self.mqtt.publish("battery", batt, retain=True)
        with STATE.lock:
            hist, mode_str, derived = list(STATE.batt_hist), STATE.mode_str, STATE.derived
        rising = len(hist) >= 2 and hist[-1][1] > min(b for _, b in hist)
        full = bool(hist) and hist[-1][1] >= 100 and derived == "charging"
        if mode_str is not None and not re.search(r"clean|mopping|exploration|spot|map|pause", mode_str) and (rising or full):
            if derived != "charging":
                with STATE.lock:
                    STATE.derived = "charging"
                self.mqtt.publish("state", "charging", retain=True)
                log("state: charging (battery rising after %s)" % mode_str)
                dp = map_dock()
                wire = {"type": "pose", "src": "lio", "x": dp["x"], "y": dp["y"], "yaw": dp["yaw"],
                        "docked": True, "frame": "map-dock"}
                with STATE.lock:
                    STATE.pose = wire
                if WS is not None:
                    WS.broadcast(wire)
        if "168" in dps:
            raw = dps["168"]
            if isinstance(raw, str):
                try:
                    raw = base64.b64decode(raw)
                except Exception:
                    raw = None
            dec = decode_consumables(raw) if raw else None
            self.mqtt.publish("consumables",
                              {"state": "ok" if dec else "unknown",
                               "items": dec or {}}, retain=True)
        else:
            self.mqtt.publish("consumables",
                              {"state": "unavailable",
                               "note": "DP168 not exposed on LAN (cloud-only)"},
                              retain=True)

    def _try_key_refresh(self):
        if self.refresh_tried:
            return
        self.refresh_tried = True
        script = self.cfg.get("KEY_REFRESH_SCRIPT", "")
        if not (os.environ.get("EUFY_USER") and os.environ.get("EUFY_PASS")):
            log("tuya: key refresh skipped — EUFY_USER/EUFY_PASS not set")
            self.mqtt.publish("key_alert", "rotated", retain=True)
            return
        if not os.path.exists(script):
            log("tuya: key refresh script not found: %s" % script)
            self.mqtt.publish("key_alert", "rotated", retain=True)
            return
        try:
            out = subprocess.run([sys.executable, script], capture_output=True,
                                 text=True, timeout=60, env=os.environ.copy())
            for line in out.stdout.splitlines():
                if line.startswith("localKey:"):
                    key = line.split(":", 1)[1].strip()
                    if len(key) == 16:
                        self.cfg["L60_LOCAL_KEY"] = key
                        log("tuya: localKey refreshed from cloud (update config.env!)")
                        self.mqtt.publish("key_alert",
                                          "refreshed_update_config_env", retain=True)
                        return
            log("tuya: key refresh script did not return a valid localKey")
        except (OSError, subprocess.SubprocessError) as e:
            log("tuya: key refresh failed: %s" % e)
        self.mqtt.publish("key_alert", "rotated", retain=True)

    def _stale(self, action, t0):
        # A motion command that waited >60 s (tuya reconnecting) is dropped, not fired late.
        if action in MOTION and time.time() - t0 > 60:
            log("tuya: DROPPED stale %s (queued %.0fs ago)" % (action, time.time() - t0))
            return True
        return False

    def handle_command(self, action, payload):
        # Known actions always queue (so toggles can also be turned OFF, e.g.
        # boostiq/fan/volume); other actions still drop empty/off payloads.
        known = ("locate", "boostiq", "volume", "fan", "start", "pause", "resume", "dock", "spot", "fast_map", "room_clean", "goto", "zone_clean", "set_dp", "map_edit", "decloud_tuya",
                 "nogo_add", "nogo_remove", "nogo_clear", "nogo_sync", "fault_dismiss", "failsafe",
                 "nogo_profile", "hotspot_avoid", "hotspot_add", "hotspot_remove", "hotspot_quad")
        if action in MOTION:
            with STATE.lock:
                STATE.motion_t = time.time()     # reopen the live stream before it moves
        # While the vac is unreachable the tuya thread never drains the queue — apply no-go/fault
        # edits to the STORE right away (so the map shows them); run() pushes them on reconnect.
        if action.startswith("nogo_") or action in ("fault_dismiss", "hotspot_avoid", "hotspot_add", "hotspot_remove", "hotspot_quad"):
            with STATE.lock:
                up = STATE.tuya_ok
            if not up:
                class _Offline:
                    def set_dps(self, _):
                        raise OSError("vacuum offline")
                try:
                    self._nogo_cmd(_Offline(), action, payload)
                except OSError:
                    pass
                return
        if action in MOTION:
            with STATE.lock:
                up = STATE.tuya_ok
            if not up:
                log("tuya: DROPPED %s — vacuum offline (motion commands are never queued)" % action)
                self.mqtt.publish("cmd_result", {"cmd": action, "ok": False, "why": "offline"}, retain=False)
                return
        if action in known or payload.lower() not in ("off", "false", "0", ""):
            self.cmds.put((action, payload, time.time()))


# ---------------------------------------------------------------------------
# Everest side (direct /tmp/everest_sock via everest_relay :6669)
# Replaces Tuya :6668 + /oem/bin/systemApp + /oem/bin/cloud_cli
# ---------------------------------------------------------------------------


class EverestSide:
    """Direct native control & telemetry client to everest_relay on TCP :6669."""

    def __init__(self, cfg, mqtt, trail=None, recorder=None):
        self.cfg = cfg
        self.mqtt = mqtt
        self.trail = trail
        self.recorder = recorder
        self.cmds = queue.Queue()
        self._seq = 1
        self._everest_up = False
        self._last_pub = {}
        self._last_clean = ("normal", 1)  # ("normal",1=auto|3=spot|4=dock) or ("rich",6=zone|7=rooms)
        self._last_wmode = 0
        self._last_state = "idle"

    def _next_seq(self):
        self._seq = (self._seq + 1) & 0x7FFFFFFF
        if self._seq == 0:
            self._seq = 1
        return self._seq

    def _send(self, sock, cmd, payload=b""):
        seq = self._next_seq()
        sock.sendall(EP.pack_frame(cmd, payload, serialno=seq))
        return seq

    def run(self):
        backoff = float(self.cfg["RECONNECT_S"])
        host = self.cfg["L60_HOST"]
        port = int(self.cfg.get("EVEREST_PORT", "6669"))
        while True:
            sock = None
            try:
                sock = socket.create_connection((host, port), timeout=8)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                try:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
                except OSError:
                    pass
                sock.settimeout(0.2)
                log("everest: connected %s:%d" % (host, port))
                self._everest_up = False
                self._last_pub = {}
                parser = EP.FrameParser()
                self._send(sock, EP.CMD_RELAY_STATUS)
                self._send(sock, EP.CMD_GET_CONSUM_REQ)
                try:
                    self.mqtt.publish("decloud", "on", retain=True)
                except Exception:
                    pass
                last_ping = time.monotonic()
                last_consum = time.monotonic()
                last_rx = time.monotonic()
                backoff = float(self.cfg["RECONNECT_S"])

                while True:
                    # 1. Drain queued commands immediately
                    try:
                        while True:
                            action, payload, t0 = self.cmds.get_nowait()
                            if not self._stale(action, t0):
                                try:
                                    self._exec(sock, action, payload)
                                except OSError:
                                    raise
                                except Exception as e:  # noqa: BLE001 — bad payload must not kill control loop
                                    log("everest: bad command %s (%r): %s" % (action, payload, e))
                    except queue.Empty:
                        pass

                    # 2. Read frames from relay
                    try:
                        data = sock.recv(65536)
                        if not data:
                            raise OSError("relay closed connection")
                        last_rx = time.monotonic()
                        for cmd, seq, ts, body in parser.feed(data):
                            self._on_frame(sock, cmd, seq, ts, body)
                    except socket.timeout:
                        pass

                    # 3. Periodic keepalive + consumables poll + trail flush
                    now_m = time.monotonic()
                    if now_m - last_rx > 45.0:
                        raise OSError("relay silent for 45s")
                    if now_m - last_ping >= 15.0:
                        self._send(sock, EP.CMD_RELAY_STATUS)
                        last_ping = now_m
                    if self._everest_up and now_m - last_consum >= 600.0:
                        self._send(sock, EP.CMD_GET_CONSUM_REQ)
                        last_consum = now_m
                    if self.trail is not None:
                        try:
                            self.trail.flush()
                        except Exception as e:  # noqa: BLE001
                            log("everest: trail flush failed: %s" % e)
            except (OSError, ValueError) as e:
                log("everest: %s — retry in %.0fs" % (e, backoff))
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass
                self._everest_up = False
                with STATE.lock:
                    STATE.tuya_ok = False
            time.sleep(backoff)
            backoff = min(backoff * 2, 60)

    def _pub_changed(self, topic, val, retain=True):
        if self._last_pub.get(topic) != val:
            self._last_pub[topic] = val
            try:
                self.mqtt.publish(topic, val, retain=retain)
            except Exception as e:  # noqa: BLE001
                log("everest: publish %s skipped: %s" % (topic, e))

    def _on_frame(self, sock, cmd, seq, ts, body):
        if cmd == EP.CMD_RELAY_STATUS:
            up = bool(struct.unpack("<I", body[:4])[0]) if len(body) >= 4 else False
            was_up = self._everest_up
            self._everest_up = up
            with STATE.lock:
                STATE.tuya_ok = up
            if up and not was_up:
                log("everest: everest-server connected via relay")
                self._send(sock, EP.CMD_GET_CONSUM_REQ)
                if STORE is not None:
                    STORE.refresh_hotspots()
                    if STORE.needs_push():
                        self._nogo_push(sock)
            elif not up and was_up:
                log("everest: everest-server disconnected from relay (waiting for respawn)")
        elif cmd == EP.CMD_WORK_STATUS_NOTIFY:
            ws = EP.decode_work_status(body)
            self._handle_work_status(sock, ws)
        elif cmd == EP.CMD_POSE_NOTIFY:
            pts = EP.decode_poses(body)
            if pts:
                self._handle_poses(pts)
        elif cmd == EP.CMD_CLEAR_POSE_NOTIFY:
            if self.trail is not None:
                try:
                    self.trail.add_pose(time.time(), None, None, reset=True)
                    self.trail.flush(force=True)
                except Exception as e:  # noqa: BLE001
                    log("everest: trail reset failed: %s" % e)
            if self.recorder is not None:
                try:
                    self.recorder.on_clear_pose(time.time())
                except Exception as e:  # noqa: BLE001
                    log("everest: recorder clear failed: %s" % e)
        elif cmd == EP.CMD_GET_CONSUM_RSP:
            dec = EP.decode_consumables(body)
            self.mqtt.publish("consumables", {
                "state": "ok" if dec.get("items") else "unknown",
                "items": dec.get("items") or {},
                "src": "everest",
            }, retain=True)
        elif cmd in (EP.CMD_NORMAL_CLEAN_RSP, EP.CMD_RICH_CLEAN_RSP, EP.CMD_SET_AREA_RSP,
                     EP.CMD_SET_VIRWALL_RSP, EP.CMD_SET_USER_CFG_RSP, EP.CMD_SEEK_LOC_RSP):
            log("everest: rsp cmd=%d seq=%d len=%d" % (cmd, seq, len(body)))

    def _handle_work_status(self, sock, ws):
        now = time.time()
        self._everest_up = True
        self._last_wmode = ws["working_mode"]
        self._last_state = ws["state"]
        if ws["working_mode"] in (30, 31):
            self._last_clean = ("rich", 6)
        elif ws["working_mode"] in (25, 26):
            self._last_clean = ("rich", 7)
        elif ws["working_mode"] in (1, 4, 20, 21, 36, 37):
            self._last_clean = ("normal", 1)
        elif ws["working_mode"] == 6:
            self._last_clean = ("normal", 3)

        batt_pct = ws["battery"]
        batt_obj = None
        if batt_pct is not None:
            batt_obj = {"level": batt_pct / 100.0,
                        "voltage": ws["voltage"] or 0.0,
                        "temp": ws["temp"] or 0.0}
        state_str = ws["state"]
        real_fault = ws["real_fault"]
        docked = ws["docked"]

        with STATE.lock:
            STATE.tuya_ok = True
            STATE.docked = docked
            if batt_obj is not None:
                STATE.batt = batt_obj
                STATE.batt_t = now
            STATE.mode = ["MODE_" + state_str.upper()]
            STATE.mode_str = state_str
            STATE.derived = None
            if real_fault:
                STATE.bridge_error = None
            keep_bridge_err = STATE.bridge_error is not None
            cur_pose = STATE.pose

        # Park the glyph at the dock pose when docked
        if docked and (cur_pose is None or not cur_pose.get("docked")):
            dp = map_dock()
            wire = {"type": "pose", "src": "lio", "x": dp["x"], "y": dp["y"], "yaw": dp["yaw"],
                    "docked": True, "frame": "map-dock"}
            with STATE.lock:
                STATE.pose = wire
            if WS is not None:
                WS.broadcast(wire)

        if batt_pct is not None:
            bpay = {"level": batt_pct, "src": "everest"}
            if ws["voltage"] is not None:
                bpay["voltage"] = ws["voltage"]
            if ws["temp"] is not None:
                bpay["temp"] = ws["temp"]
            self.mqtt.publish("battery", bpay, retain=True)

        self._pub_changed("state", state_str)
        if ws["fan"]:
            self._pub_changed("fan", ws["fan"])
        self._pub_changed("boostiq", "on" if ws["carpet_turbo"] else "off")
        self._pub_changed("volume", str(ws["volume"]))

        if real_fault:
            code = ws.get("fault_name") or ("FAULT_%d" % real_fault)
            err_pay = {"error": code, "all": [code], "code": ws.get("eufy_fault_code") or real_fault,
                       "everest_code": real_fault}
            self._pub_changed("error", err_pay)
            if STORE is not None:
                try:
                    p = cur_pose if is_map_pose(cur_pose) else None
                    ent = STORE.record_fault([code], p, batt_pct, state_str)
                    if ent:
                        log("everest: fault %s at %s,%s" % (code, ent["x"], ent["y"]))
                        self.mqtt.publish("fault", ent, retain=False)
                        self.mqtt.publish("faults/last", ent, retain=True)
                except Exception as e:  # noqa: BLE001
                    log("everest: fault journal failed: %s" % e)
        elif not keep_bridge_err:
            self._pub_changed("error", {"error": "EXCEPTION_NONE", "all": ["EXCEPTION_NONE"]})

        if self.trail is not None:
            self.trail.set_state(state_str)
        if self.recorder is not None:
            try:
                self.recorder.on_work_status(now, ws)
            except Exception as e:  # noqa: BLE001
                log("everest: recorder work_status failed: %s" % e)

        if STORE is not None:
            STORE.refresh_hotspots()
            if STORE.needs_push():
                self._nogo_push(sock)

    def _handle_poses(self, pts):
        with STATE.lock:
            dk = STATE.docked
        active_move = self._last_state in ("cleaning", "returning", "spot", "manual")
        now = time.time()
        last_wire = None
        was_empty = self.trail is not None and len(self.trail.data.get("path", [])) == 0
        for p in pts:
            x, y, phi = p["x"], p["y"], p["phi"]
            if dk and not active_move and abs(x) < 1e-4 and abs(y) < 1e-4:
                continue
            off_dock = (not dk) or active_move
            last_wire = {"type": "pose", "src": "lio",
                         "x": round(x, 4), "y": round(y, 4), "yaw": round(phi, 5),
                         "frame": "everest-map"}
            if not off_dock:
                last_wire["docked"] = True
            if self.trail is not None and off_dock:
                self.trail.add_pose(now, x, y, state=self._last_state)
            if self.recorder is not None and off_dock:
                try:
                    self.recorder.on_pose(now, x, y, phi)
                except Exception as e:  # noqa: BLE001
                    log("everest: recorder pose failed: %s" % e)
        if was_empty and self.trail is not None and self.trail.data.get("path"):
            try:
                self.trail.flush(force=True)
            except Exception as e:  # noqa: BLE001
                log("everest: trail flush failed: %s" % e)
        if last_wire is not None:
            with STATE.lock:
                STATE.pose = last_wire
            if WS is not None:
                WS.broadcast(last_wire)

    def _arm_start_watch(self, action):
        now = time.time()
        clear_err = False
        with STATE.lock:
            if STATE.bridge_error is not None:
                STATE.bridge_error = None
                clear_err = True
            if STATE.docked is not False:
                STATE.pending_start = {"cmd": action, "t": now}
        if clear_err:
            self._last_pub.pop("error", None)
            self.mqtt.publish("error", {"error": "EXCEPTION_NONE", "all": ["EXCEPTION_NONE"]}, retain=True)

    def _clear_start_watch(self, clear_err=False):
        did_clear = False
        with STATE.lock:
            STATE.pending_start = None
            if clear_err and STATE.bridge_error is not None:
                STATE.bridge_error = None
                did_clear = True
        if did_clear:
            self._last_pub.pop("error", None)
            self.mqtt.publish("error", {"error": "EXCEPTION_NONE", "all": ["EXCEPTION_NONE"]}, retain=True)

    def _is_paused(self):
        return self._last_state == "paused" or self._last_wmode in (4, 8, 9, 21, 26, 31, 35, 37, 49)

    def _pause_resume_target(self):
        wm = self._last_wmode
        if wm in (30, 31):
            return EP.CMD_RICH_CLEAN_REQ, 6
        if wm in (25, 26):
            return EP.CMD_RICH_CLEAN_REQ, 7
        if wm in (1, 4, 20, 21, 36, 37):
            return EP.CMD_NORMAL_CLEAN_REQ, 1
        if wm in (5, 10, 11, 33):
            return EP.CMD_NORMAL_CLEAN_REQ, 4
        if wm == 6:
            return EP.CMD_NORMAL_CLEAN_REQ, 3
        kind, ctype = self._last_clean
        return (EP.CMD_RICH_CLEAN_REQ if kind == "rich" else EP.CMD_NORMAL_CLEAN_REQ), ctype

    def _exec(self, sock, action, payload):
        if action == "start":
            if self._is_paused():
                # Map/home cards send l60/cmd/start while paused to resume the active job.
                # In everest-server, ctrl_value=1 resumes the matching clean_type (ctrl_value=2 pauses).
                cmd_id, ctype = self._pause_resume_target()
                self._send(sock, cmd_id, EP.encode_clean_ctrl(ctype, 1))
                log("everest: resume via start (cmd=%d type=%d)" % (cmd_id, ctype))
            else:
                self._last_clean = ("normal", 1)
                if self.recorder is not None:
                    self.recorder.expect_mode(None)
                self._send(sock, EP.CMD_NORMAL_CLEAN_REQ, EP.encode_clean_ctrl(1, 1))
                self._arm_start_watch("start")
                log("everest: start auto clean")
        elif action == "pause":
            cmd_id, ctype = self._pause_resume_target()
            self._send(sock, cmd_id, EP.encode_clean_ctrl(ctype, 2))
            self._clear_start_watch(clear_err=False)
            log("everest: pause (cmd=%d type=%d)" % (cmd_id, ctype))
        elif action == "resume":
            cmd_id, ctype = self._pause_resume_target()
            self._send(sock, cmd_id, EP.encode_clean_ctrl(ctype, 1))
            log("everest: resume (cmd=%d type=%d)" % (cmd_id, ctype))
        elif action == "stop":
            self._send(sock, EP.CMD_NORMAL_CLEAN_REQ, EP.encode_clean_ctrl(0, 0))
            self._clear_start_watch(clear_err=False)
            log("everest: stop (idle)")
        elif action == "dock":
            self._last_clean = ("normal", 4)
            self._send(sock, EP.CMD_NORMAL_CLEAN_REQ, EP.encode_clean_ctrl(4, 1))
            self._clear_start_watch(clear_err=True)
            log("everest: dock")
        elif action == "spot":
            if self._last_wmode != 0:
                self._send(sock, EP.CMD_NORMAL_CLEAN_REQ, EP.encode_clean_ctrl(0, 0))
                time.sleep(0.5)
            self._last_clean = ("normal", 3)
            self._send(sock, EP.CMD_NORMAL_CLEAN_REQ, EP.encode_clean_ctrl(3, 1))
            self._arm_start_watch("spot")
            log("everest: spot clean")
        elif action == "room_clean":
            spec = json.loads(payload)
            if not isinstance(spec, dict):
                raise ValueError("room_clean expects a JSON object")
            rooms = spec.get("rooms") or []
            if not rooms:
                log("everest: room_clean with no rooms")
                return
            if self._last_wmode != 0:
                self._send(sock, EP.CMD_NORMAL_CLEAN_REQ, EP.encode_clean_ctrl(0, 0))
                time.sleep(0.5)
            ev_rooms = EP.dp_rooms_to_everest(rooms)
            # Runs as WorkingMode 36/37 like an auto clean, so pause/resume go through cmd=1 type=1
            self._last_clean = ("normal", 1)
            if self.recorder is not None:
                self.recorder.expect_mode("rooms")
            self._send(sock, EP.CMD_NORMAL_CLEAN_REQ, EP.encode_room_clean(rooms))
            self._arm_start_watch("room_clean")
            log("everest: room_clean dp=%s -> everest=%s" % (rooms, ev_rooms))
        elif action in ("zone_clean", "goto"):
            spec = json.loads(payload)
            try:
                if action == "goto":
                    quad, times, _mid = goto_spec_quad(spec)
                else:
                    quad, times, _mid = zone_spec_quad(spec)
            except (KeyError, ValueError, TypeError) as e:
                log("everest: %s rejected — %s (%r)" % (action, e, spec))
                return
            # Exit any active/paused clean first; otherwise cmd=5 type=6 ctrl=1 resumes the old paused zone
            if self._last_wmode != 0:
                self._send(sock, EP.CMD_NORMAL_CLEAN_REQ, EP.encode_clean_ctrl(0, 0))
                time.sleep(0.5)
            if times > 1:
                self._send(sock, EP.CMD_SET_USER_CFG_REQ, EP.encode_user_config(repeat_clean=times))
            self._send(sock, EP.CMD_SET_AREA_REQ, EP.encode_set_areas([quad], map_id=0))
            time.sleep(0.1)
            self._last_clean = ("rich", 6)
            self._send(sock, EP.CMD_RICH_CLEAN_REQ, EP.encode_clean_ctrl(6, 1))
            self._arm_start_watch(action)
            log("everest: %s %s x%d" % (action, [(round(px, 2), round(py, 2)) for px, py in quad], times))
        elif action == "fan":
            level = payload.strip()
            if level not in EP.FAN_TO_BLOWER:
                log("everest: ignoring unknown fan level %r" % level)
                return
            bl = EP.FAN_TO_BLOWER[level]
            self._send(sock, EP.CMD_SET_USER_CFG_REQ, EP.encode_user_config(blower_level=bl))
            log("everest: fan -> %s (blower=%d)" % (level, bl))
        elif action == "boostiq":
            on = payload.strip().lower() in ("1", "true", "on", "yes")
            self._send(sock, EP.CMD_SET_USER_CFG_REQ, EP.encode_user_config(carpet_turbo=on))
            log("everest: boostiq -> %s" % on)
        elif action == "volume":
            try:
                vol = max(0, min(100, int(float(payload.strip()))))
            except ValueError:
                log("everest: bad volume payload %r" % payload)
                return
            self._send(sock, EP.CMD_SET_USER_CFG_REQ, EP.encode_user_config(volume=vol))
            log("everest: volume -> %d" % vol)
        elif action == "locate":
            self._send(sock, EP.CMD_SEEK_LOC_REQ)
            log("everest: locate beep")
        elif action == "failsafe":
            on = payload.strip().lower() in ("1", "true", "on", "yes")
            FAILSAFE.enabled = on
            STORE.link["failsafe_enabled"] = on
            log("failsafe -> %s" % ("ON" if on else "OFF"))
        elif action == "decloud_tuya":
            # In Everest mode cloud_cli/systemApp are replaced; keep blackhole routes toggleable
            TuyaSide._decloud_tuya(self, payload.strip().lower() in ("1", "true", "on", "yes"))
        elif action in ("nogo_add", "nogo_remove", "nogo_clear", "nogo_sync", "fault_dismiss",
                        "nogo_profile", "hotspot_avoid", "hotspot_add", "hotspot_remove", "hotspot_quad"):
            self._nogo_cmd(sock, action, payload)
        else:
            log("everest: unsupported/unknown command %r" % action)

    def _nogo_cmd(self, sock, action, payload):
        try:
            spec = json.loads(payload) if payload and payload.strip().startswith("{") else {}
            if action == "hotspot_quad":
                if not STORE.hotspot_quad(str(spec.get("id", "")), l60_store.clean_quad(spec.get("quad"))):
                    log("nogo: hotspot_quad - no spot %r" % spec.get("id"))
                if STORE.needs_push():
                    self._nogo_push(sock)
                else:
                    self.mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
                return
            if action in ("hotspot_add", "hotspot_remove"):
                if action == "hotspot_add":
                    if spec.get("here"):
                        with STATE.lock:
                            p = dict(STATE.pose or {})
                        if not is_map_pose(p):
                            log("nogo: hotspot_add here — no map-frame pose right now")
                            self.mqtt.publish("cmd_result", {"cmd": action, "ok": False, "why": "no_pose"}, retain=False)
                            return
                        x, y = float(p["x"]), float(p["y"])
                    else:
                        x, y = float(spec["x"]), float(spec["y"])
                    if not (math.isfinite(x) and math.isfinite(y)) or abs(x) > 100 or abs(y) > 100:
                        log("nogo: hotspot_add rejected — bad point %r" % spec)
                        return
                    hid = STORE.manual_add(x, y, spec.get("radius", 0.6), spec.get("label", ""),
                                           bool(spec.get("avoid", True)),
                                           l60_store.clean_quad(spec["quad"]) if spec.get("quad") else None)
                    log("nogo: manual hotspot %s at (%.2f,%.2f)" % (hid, x, y))
                else:
                    ok = STORE.hotspot_remove(str(spec.get("id", "")))
                    log("nogo: hotspot %s removed=%s" % (spec.get("id"), ok))
                    if not ok:
                        self.mqtt.publish("cmd_result", {"cmd": action, "ok": False, "why": "unknown_hotspot"}, retain=False)
                        self.mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
                        return
                if not STORE.needs_push():
                    self.mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
                    return
                self._nogo_push(sock)
                return
            if action in ("nogo_profile", "hotspot_avoid"):
                if action == "nogo_profile":
                    prof = spec.get("profile") if spec else payload
                    if STORE.set_profile(prof or "home"):
                        log("nogo: profile -> %s" % STORE.nogo.get("profile"))
                else:
                    STORE.hotspot_avoid(str(spec.get("id", "")), bool(spec.get("on", True)))
                    log("nogo: hotspot %s avoid=%s" % (spec.get("id"), bool(spec.get("on", True))))
                STORE.refresh_hotspots()
                if not STORE.needs_push():
                    self.mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
                    return
                self._nogo_push(sock)
                return
            if action == "nogo_add":
                quad = spec.get("quad") or l60_store.square(float(spec["x"]), float(spec["y"]),
                                                            max(0.3, min(3.0, float(spec.get("size", 1.0)))))
                z = STORE.nogo_add(quad, str(spec.get("label", ""))[:40], str(spec.get("src", "manual"))[:40])
                log("nogo: added %s (%s)" % (z["id"], z["src"]))
            elif action == "nogo_remove":
                if not STORE.nogo_remove(str(spec.get("id", ""))):
                    log("nogo: remove — no zone %r" % spec.get("id"))
                    return
            elif action == "nogo_clear":
                STORE.nogo_clear()
            elif action == "fault_dismiss":
                STORE.dismiss_fault(str(spec.get("id", "")))
                self._clear_start_watch(clear_err=True)
                self.mqtt.publish("faults/changed", str(int(time.time())), retain=False)
                return
            self._nogo_push(sock)
        except OSError:
            raise
        except Exception as e:  # noqa: BLE001
            log("nogo: bad %s payload %r: %s" % (action, payload, e))

    def _nogo_push(self, sock):
        zones, sig, walls, map_id = STORE.push_snapshot()
        body = EP.encode_virwalls(
            forbidden_zones=[z["quad"] for z in zones],
            virtual_walls=walls,
            map_id=map_id,
        )
        try:
            if sock is None:
                raise OSError("vacuum offline")
            self._send(sock, EP.CMD_SET_VIRWALL_REQ, body)
        except OSError as e:
            STORE.nogo_mark(False)
            self.mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
            log("nogo: push deferred (%s) — kept pending" % e)
            raise
        STORE.nogo_mark(True, sig)
        self.mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
        log("nogo: pushed %d zone(s) + %d wall(s) via cmd=72 (profile %s)"
            % (len(zones), len(walls), STORE.nogo.get("profile")))

    def _stale(self, action, t0):
        if action in MOTION and time.time() - t0 > 60:
            log("everest: DROPPED stale %s (queued %.0fs ago)" % (action, time.time() - t0))
            return True
        return False

    def handle_command(self, action, payload):
        known = ("locate", "boostiq", "volume", "fan", "start", "pause", "resume", "stop", "dock", "spot",
                 "room_clean", "goto", "zone_clean", "decloud_tuya",
                 "nogo_add", "nogo_remove", "nogo_clear", "nogo_sync", "fault_dismiss", "failsafe",
                 "nogo_profile", "hotspot_avoid", "hotspot_add", "hotspot_remove", "hotspot_quad")
        if action in MOTION:
            with STATE.lock:
                STATE.motion_t = time.time()
        if action.startswith("nogo_") or action in ("fault_dismiss", "hotspot_avoid", "hotspot_add", "hotspot_remove", "hotspot_quad"):
            with STATE.lock:
                up = STATE.tuya_ok
            if not up:
                try:
                    self._nogo_cmd(None, action, payload)
                except OSError:
                    pass
                return
        if action in MOTION:
            with STATE.lock:
                up = STATE.tuya_ok
            if not up:
                log("everest: DROPPED %s — vacuum offline" % action)
                self.mqtt.publish("cmd_result", {"cmd": action, "ok": False, "why": "offline"}, retain=False)
                return
        if action in known or payload.lower() not in ("off", "false", "0", ""):
            self.cmds.put((action, payload, time.time()))


# ---------------------------------------------------------------------------
# MRPT pump
# ---------------------------------------------------------------------------


_DUMP = {"t": 0.0}
_TAILERR = {"t": -1e9}


def _dump306(frame):
    try:
        d = os.environ.get("L60_DIR", HERE)
        with STATE.lock:
            mode = STATE.mode_str or ""
        active = mode and not re.match(r"^(idle|charging)$", mode)
        if not os.path.exists(os.path.join(d, "DUMP306")):
            return
        now = time.time()
        if now - _DUMP["t"] < 0.5:
            return
        _DUMP["t"] = now
        path = os.path.join(d, "dump306.log")
        if os.path.exists(path) and os.path.getsize(path) > 8 * 1024 * 1024:
            os.replace(path, path + ".1")
        with open(path, "a") as f:
            f.write("%.2f %s %s\n" % (now, mode, frame.get("raw", b"").hex()))
    except Exception:  # noqa: BLE001 — capture must never disturb the stream
        pass


ACTIVE_MODE = re.compile(r"clean|mopping|exploration|spot|map|pause")


class _Park(Exception):
    """Leave the :6000 session on purpose."""


def stream_unneeded(ws):
    """True only when the device itself says it is docked, it is idle, nobody has the live view open
    and no motion command is recent. Anything unknown (recording tail down, no mode yet) -> False."""
    if TAIL is None or TAIL.docked() is not True or ws.client_count():
        return False
    with STATE.lock:
        mode, moved = STATE.mode_str, STATE.motion_t
    return bool(mode) and not ACTIVE_MODE.search(mode) and time.time() - moved > 60


def link_alive(snap):
    """Is the vacuum reachable? Parked, :6000 says nothing, so the SSH recording tail stands in for
    it: a hung control port can still be distinguished from an offline robot."""
    return bool(snap["mrpt_ok"] or snap["tuya_ok"]
                or (snap["parked"] and TAIL is not None and TAIL.status()["alive"]))


def park_wait(cfg, ws):
    """Sit disconnected. -> True when it is time for a battery sample, False when the stream is needed."""
    end = time.monotonic() + float(cfg["PARK_SAMPLE_EVERY_S"])
    while time.monotonic() < end:
        if not stream_unneeded(ws):
            return False
        time.sleep(0.5)
    return True


def mrpt_loop(cfg, mqtt, ws):
    # The vacuum pushes ~20 KB/s down :6000 for as long as a client is connected, even docked (the
    # same stale lidar scan 10x/s, and cannot be asked for less, so the bridge hangs up
    # while the stream is not needed ("parked").
    # In EVEREST_MODE=1, telemetry (battery/state/faults/pose/trail) all come over :6669, so :6000
    # is STRICTLY on-demand for live lidar scans when a WebSocket viewer is connected (zero idle
    # connections and zero 10-min battery probes on :6000).
    everest_mode = cfg.get("EVEREST_MODE", "0") == "1"
    park_after = float(cfg["PARK_AFTER_S"])
    sample = False
    backoff = float(cfg["RECONNECT_S"])
    host, port = cfg["L60_HOST"], int(cfg["MRPT_PORT"])
    last_batt_pub = 0.0
    last_grid_cache = 0.0
    if everest_mode:
        with STATE.lock:
            STATE.parked = True
        log("mrpt: EVEREST_MODE=1 — viewer-only (closed while ws_clients=0)")
    while True:
        if everest_mode and ws.client_count() == 0:
            with STATE.lock:
                STATE.mrpt_ok = False
                STATE.parked = True
            time.sleep(0.5)
            continue
        sock = None
        try:
            sock = socket.create_connection((host, port), timeout=8)
            sock.settimeout(30)
            if not sample:
                log("mrpt: connected %s:%d" % (host, port))
            t_conn = quiet_t = time.monotonic()
            with STATE.lock:
                STATE.mrpt_ok = True
                if everest_mode:
                    STATE.parked = False
            got_frame = False
            parser = mrpt_lib.StreamParser()
            while True:
                now = time.monotonic()
                if everest_mode:
                    if ws.client_count() > 0:
                        quiet_t = now
                    elif now - quiet_t > 15.0:
                        raise _Park()
                elif park_after > 0:
                    if not stream_unneeded(ws):
                        quiet_t = now
                        if sample:
                            sample = False
                            with STATE.lock:
                                STATE.parked = False
                            log("mrpt: stream needed again, staying connected")
                    elif got_frame and now - (t_conn if sample else quiet_t) > (
                            float(cfg["PARK_SAMPLE_S"]) if sample else park_after):
                        raise _Park()
                data = sock.recv(65536)
                if not data:
                    raise OSError("stream closed")
                for mtype, frame in parser.feed(data):
                    if frame is None:
                        continue
                    if not got_frame:
                        got_frame = True
                        backoff = float(cfg["RECONNECT_S"])  # reset only on a working session
                    kind = frame.get("kind")
                    if kind == "state":
                        if everest_mode:
                            continue  # EverestSide owns pose + battery in EVEREST_MODE
                        _dump306(frame)
                        wire = pose_to_wire(frame)          # odometry frame (drifts)
                        wire["frame"] = "odom"
                        if TAIL is not None:
                            try:
                                TAIL.add_odom(time.time(), frame["x"], frame["y"], frame["yaw"])
                                lp = TAIL.live_pose((frame["x"], frame["y"], frame["yaw"]))
                            except Exception as e:  # noqa: BLE001
                                lp = None
                                if time.monotonic() - _TAILERR["t"] > 300:
                                    _TAILERR["t"] = time.monotonic()
                                    log("bagtail live_pose failed (odom fallback): %r" % e)
                            if lp:
                                wire = {"type": "pose", "src": "lio", "x": lp["x"], "y": lp["y"],
                                        "yaw": lp["yaw"], "frame": lp["src"]}
                                if lp.get("docked"):
                                    wire["docked"] = True
                        with STATE.lock:
                            STATE.odom = {"x": frame["x"], "y": frame["y"], "yaw": frame["yaw"]}
                            STATE.pose = wire
                            STATE.batt = {"level": frame["batt_level"],
                                          "voltage": frame["batt_v"],
                                          "temp": frame["batt_temp"]}
                            if 0.0 <= frame["batt_level"] <= 1.05 and frame["batt_v"] > 5:
                                STATE.batt_t = time.time()
                        ws.broadcast(wire)
                        now = time.monotonic()
                        if now - last_batt_pub > float(cfg["STATE_PUBLISH_S"]):
                            last_batt_pub = now
                            with STATE.lock:
                                mrpt_ok = time.time() - STATE.batt_t < 30
                            if mrpt_ok:
                                mqtt.publish("battery", {
                                    "level": round(frame["batt_level"] * 100),
                                    "voltage": round(frame["batt_v"], 2),
                                    "temp": round(frame["batt_temp"], 1),
                                    "src": "mrpt306"}, retain=True)
                    elif kind == "lidar":
                        msg = lidar_to_wire(frame)
                        if msg:
                            ws.broadcast(msg)
                    elif kind == "mode":
                        if everest_mode:
                            continue  # EverestSide owns state in EVEREST_MODE
                        with STATE.lock:
                            STATE.mode = frame["strings"]
                        state_str = ",".join(
                            s.replace("MODE_", "").lower() for s in frame["strings"]
                            if s.startswith("MODE_")) or \
                            (frame["strings"][0] if frame["strings"] else "unknown")
                        with STATE.lock:
                            changed = state_str != STATE.mode_str
                            prev_mode, last_pose = STATE.mode_str, STATE.pose
                            STATE.mode_str = state_str
                            if changed:
                                STATE.derived = None     # a real mode change supersedes "charging"
                            keep = STATE.derived
                        if changed or not keep:
                            mqtt.publish("state", state_str, retain=True)
                    elif kind == "exception":
                        if everest_mode:
                            continue  # EverestSide owns faults in EVEREST_MODE
                        real_err = [s for s in (frame["strings"] or []) if s not in l60_store.IGNORE]
                        with STATE.lock:
                            STATE.errors = frame["strings"]
                            pose, batt, mode = STATE.pose, STATE.batt, STATE.mode
                            if real_err:
                                STATE.bridge_error = None
                            keep_bridge_err = STATE.bridge_error is not None
                        if STORE is not None:
                            try:
                                if not is_map_pose(pose):
                                    pose = None      # odometry is not a position — journal without one
                                ent = STORE.record_fault(frame["strings"], pose,
                                                         round(batt["level"] * 100) if batt else None,
                                                         ",".join(mode or []))
                                if ent:
                                    log("fault: %s at %s,%s" % (ent["codes"], ent["x"], ent["y"]))
                                    mqtt.publish("fault", ent, retain=False)
                                    mqtt.publish("faults/last", ent, retain=True)
                            except Exception as e:  # noqa: BLE001 — journal must never kill the stream
                                log("fault journal failed: %s" % e)
                        if real_err or not keep_bridge_err:
                            mqtt.publish("error", {
                                "error": frame["strings"][0] if frame["strings"] else "none",
                                "all": frame["strings"]}, retain=True)
                    elif kind == "map" and frame.get("cells"):
                        now = time.monotonic()
                        if now - last_grid_cache > 60:
                            last_grid_cache = now
                            try:
                                import pickle
                                g = (frame["size_x"], frame["size_y"], frame["x_min"], frame["x_max"],
                                     frame["y_min"], frame["y_max"], frame["resolution"], frame["cells"])
                                pickle.dump(g, open("/tmp/l60_last_grid.pkl", "wb"))
                            except Exception:
                                pass
        except _Park:
            sock.close()
            with STATE.lock:
                STATE.mrpt_ok = False
                STATE.parked = True
            if everest_mode:
                log("mrpt: last viewer left — closed :6000")
                continue
            if not sample:
                log("mrpt: docked and nobody watching - stream closed (battery sample every %ss)"
                    % cfg["PARK_SAMPLE_EVERY_S"])
            sample = park_wait(cfg, ws)
            if not sample:
                with STATE.lock:
                    STATE.parked = False
                log("mrpt: stream needed again")
        except Exception as e:  # noqa: BLE001 — any bug must reconnect, never end the thread
            sample = False
            if sock is not None:
                sock.close()
            if not isinstance(e, (OSError, socket.timeout)):
                import traceback
                log("mrpt: UNEXPECTED %r — reconnecting | %s" % (e, traceback.format_exc()[-800:].replace("\n", " | ")))
            log("mrpt: %s — retry in %.0fs" % (e, backoff))
            with STATE.lock:
                STATE.mrpt_ok = False
                STATE.parked = everest_mode
            time.sleep(backoff)
            backoff = min(backoff * 2, 120)


# ---------------------------------------------------------------------------
# --once / --selftest
# ---------------------------------------------------------------------------


def run_once(cfg):
    log("--once: capturing one frame of each MRPT type from %s:%s ..."
        % (cfg["L60_HOST"], cfg["MRPT_PORT"]))
    want = {mrpt_lib.MT_MAP, mrpt_lib.MT_EXCEPTION, mrpt_lib.MT_MODE,
            mrpt_lib.MT_STATE, mrpt_lib.MT_LIDAR}
    sock = socket.create_connection((cfg["L60_HOST"], int(cfg["MRPT_PORT"])), timeout=8)
    sock.settimeout(30)
    parser = mrpt_lib.StreamParser()
    seen = {}
    deadline = time.monotonic() + 45
    while time.monotonic() < deadline and want - set(seen):
        try:
            data = sock.recv(65536)
        except socket.timeout:
            continue
        if not data:
            break
        for mtype, frame in parser.feed(data):
            if mtype in seen or frame is None:
                continue
            seen[mtype] = frame
            name = mrpt_lib.MSG_NAMES.get(mtype, str(mtype))
            if frame["kind"] == "state":
                print("[state/%s] x=%.3f y=%.3f yaw=%+.4f batt=%.2fV %.0f%% "
                      "temp=%.1f flags=0x%x tick=%d"
                      % (name, frame["x"], frame["y"], frame["yaw"],
                         frame["batt_v"], frame["batt_level"] * 100,
                         frame["batt_temp"], frame["flags"], frame["tick"]))
            elif frame["kind"] == "lidar":
                nvalid = sum(frame["valid"])
                rng = [r for r, v in zip(frame["ranges"], frame["valid"]) if v]
                wire = lidar_to_wire(frame)
                print("[lidar/%s] N=%d valid=%d range=[%.3f..%.3f]m "
                      "aperture=%.4f -> wire n=%s (%d b64 chars)"
                      % (name, frame["n"], nvalid,
                         min(rng) if rng else 0, max(rng) if rng else 0,
                         frame["aperture"],
                         wire["n"] if wire else 0,
                         len(wire["data"]) if wire else 0))
            elif frame["kind"] in ("mode", "exception"):
                print("[%s/%s] %s" % (frame["kind"], name, frame["strings"]))
            elif frame["kind"] == "map":
                print("[map/%s] %dx%d x=[%.2f,%.2f] y=[%.2f,%.2f] res=%.3f"
                      % (name, frame["size_x"], frame["size_y"],
                         frame["x_min"], frame["x_max"],
                         frame["y_min"], frame["y_max"], frame["resolution"]))
    sock.close()
    missing = want - set(seen)
    if missing:
        print("WARNING: never saw types %s within the capture window" % sorted(missing))
    else:
        print("MRPT: all 5 frame types captured OK")

    if cfg["L60_LOCAL_KEY"]:
        print("--once: Tuya DP_QUERY ...")
        try:
            cli = TuyaMini(cfg["L60_DEV_ID"], cfg["L60_HOST"], cfg["L60_LOCAL_KEY"],
                           port=int(cfg["TUYA_PORT"]))
            st = cli.status()
            cli.close()
            print("Tuya status:", json.dumps(st, indent=2)[:1200])
        except TuyaAuthError as e:
            print("Tuya AUTH FAILED (localKey stale?):", e)
        except (OSError, TuyaError) as e:
            print("Tuya error:", e)
    else:
        print("--once: L60_LOCAL_KEY unset, skipping Tuya query")


def check_start_watch(now, cfg, snap, docked, bl, mqtt):
    """Detect a silent start abort (e.g. everest-server crashing during relocalisation and
    respawning back into docked/idle with no device fault code). Clears automatically
    once the vac leaves the dock, on the next command, or after BRIDGE_ERROR_TTL_S."""
    timeout_s = float(cfg.get("START_TIMEOUT_S", 45))
    ttl_s = float(cfg.get("BRIDGE_ERROR_TTL_S", 300))
    dock = map_dock()
    pose = snap.get("pose")
    off_dock_pose = (is_map_pose(pose)
                     and ((pose["x"] - dock["x"]) ** 2 + (pose["y"] - dock["y"]) ** 2) ** 0.5 > 0.35)
    mode_list = ",".join(snap.get("mode") or [])

    fired = None
    clear_err = False
    with STATE.lock:
        mode_s = mode_list or (STATE.mode_str or "unknown")
        undocked = (docked is False) or off_dock_pose or (
            docked is None and bool(STATE.mode_str) and bool(ACTIVE_MODE.search(STATE.mode_str)))
        ps = STATE.pending_start
        if ps is not None:
            if undocked:
                STATE.pending_start = None
            elif now - ps["t"] >= timeout_s:
                STATE.pending_start = None
                STATE.bridge_error = {"code": "START_FAILED_STILL_DOCKED", "cmd": ps["cmd"], "t": now}
                fired = dict(ps)
        be = STATE.bridge_error
        if be is not None and not fired and (undocked or now - be["t"] >= ttl_s):
            STATE.bridge_error = None
            clear_err = True

    if fired is not None:
        code = "START_FAILED_STILL_DOCKED"
        log("ALERT: %s accepted %.0fs ago but vacuum is still docked (mode=%s, docked=%s) -> %s"
            % (fired["cmd"], now - fired["t"], mode_s, docked, code))
        mqtt.publish("error", {
            "error": code, "all": [code], "cmd": fired["cmd"],
            "at": l60_store._iso(now), "note": "Command accepted but vacuum stayed on dock",
        }, retain=True)
        mqtt.publish("cmd_result", {"cmd": fired["cmd"], "ok": False, "why": "still_docked"}, retain=False)
        if STORE is not None:
            try:
                ent = STORE.record_fault([code], pose if is_map_pose(pose) else None, bl,
                                         "start_timeout:%s" % fired["cmd"])
                if ent:
                    mqtt.publish("fault", ent, retain=False)
                    mqtt.publish("faults/last", ent, retain=True)
            except Exception as e:  # noqa: BLE001
                log("start-watch fault journal failed: %s" % e)
    elif clear_err:
        mqtt.publish("error", {"error": "EXCEPTION_NONE", "all": ["EXCEPTION_NONE"]}, retain=True)


def run_selftest():
    from tuya_mini import _selftest as aes_selftest
    aes_selftest()
    # lidar wire round-trip: 360 beams, beam 0 at -pi, beam 90 at -pi/2 etc.
    aperture = 2 * math.pi
    ranges = [1.0] * 360
    valid = bytes([1] * 360)
    frame = {"n": 360, "aperture": aperture, "max_range": 6.0,
             "ranges": ranges, "valid": valid}
    wire = lidar_to_wire(frame)
    assert wire["n"] == 360
    raw = base64.b64decode(wire["data"])
    assert len(raw) == 360 * 7
    x, y, z, inten = struct.unpack_from("<hhhB", raw, 0)
    assert (x, y, z, inten) == (-100, 0, 0, 255), (x, y, z, inten)
    x90, y90 = struct.unpack_from("<hh", raw, 90 * 7)
    assert abs(x90) <= 1 and y90 == -100, (x90, y90)  # -pi + pi/2 = -pi/2 -> -Y
    # consumables walker on a synthetic DP168 blob
    item = bytes([0x08, 0x01, 0x10, 0x64])          # {last_time:1, runtime:100}
    blob = bytes([len(item) + 2, 0x0A, len(item)]) + item
    dec = decode_consumables(blob)
    assert dec and dec["side_brush"] == {"last_time": 1, "runtime": 100}, dec
    EP._selftest()
    print("selftest OK")


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------


def main():
    cfg = load_config()
    if "--selftest" in sys.argv:
        run_selftest()
        return
    if "--once" in sys.argv:
        run_once(cfg)
        return

    global STORE, FAILSAFE
    os.environ.setdefault("WWW_DIR", cfg.get("WWW_DIR", "/config/www/l60"))
    STORE = l60_store.Store(os.environ.get("L60_DIR", HERE), cfg.get("WWW_DIR", "/config/www/l60"), log)
    FAILSAFE = l60_store.Failsafe(idle_min=float(cfg["FAILSAFE_IDLE_MIN"]), low_batt=int(cfg["FAILSAFE_LOW_BATT"]))
    FAILSAFE.enabled = STORE.link.get("failsafe_enabled", True) is not False

    everest_mode = cfg.get("EVEREST_MODE", "0") == "1"
    trail = None
    try:
        import l60_trail
        trail = l60_trail.Trail(os.path.join(cfg.get("WWW_DIR", "/config/www/l60"), "vac_trail.json"))
    except Exception as e:  # noqa: BLE001
        log("trail: disabled (%s)" % e)

    global TAIL
    if not everest_mode and os.environ.get("L60_BAGTAIL", cfg.get("BAGTAIL", "1")) != "0":
        try:
            import l60_bagtail
            TAIL = l60_bagtail.BagTail(log=log, host=cfg["L60_HOST"], trail=trail)
            TAIL.start()
            log("bagtail: following the live recording for the map-frame pose")
        except Exception as e:  # noqa: BLE001 — the bridge must run without it (odom only)
            log("bagtail: disabled (%s)" % e)
    elif everest_mode:
        log("bagtail: disabled (EVEREST_MODE=1 uses native everest-server pose + trail)")

    recorder = None
    if everest_mode:
        try:
            import l60_recorder
            recorder = l60_recorder.CleanRecorder(
                bags_dir=cfg.get("BAGS_DIR", "/share/l60/vac_bags"),
                www_dir=cfg.get("WWW_DIR", "/config/www/l60"),
                l60_dir=os.environ.get("L60_DIR", HERE),
                dock_fn=map_dock,
                log=log,
            )
            log("recorder: native clean recording + auto-hotspot pipeline enabled (%s)"
                % cfg.get("BAGS_DIR", "/share/l60/vac_bags"))
        except Exception as e:  # noqa: BLE001
            log("recorder: disabled (%s)" % e)

    ctrl = EverestSide(cfg, None, trail=trail, recorder=recorder) if everest_mode else TuyaSide(cfg, None)
    mqtt = MqttLink(cfg, ctrl.handle_command)
    ctrl.mqtt = mqtt
    if recorder is not None:
        def _after_pipeline():
            if STORE is not None and STORE.refresh_hotspots(force=True):
                log("nogo: hotspot layer updated from native recording (%d away zone(s))"
                    % len(STORE.nogo.get("away_zones", [])))
                mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
        recorder.on_pipeline_done = _after_pipeline

    def on_ws_text(client, text):
        # cards send {"ping": t0}; answer {"type":"pong","t0":t0}
        try:
            j = json.loads(text)
        except ValueError:
            return
        if "ping" in j:
            client.send(json.dumps({"type": "pong", "t0": j["ping"]}))

    def on_ws_connect(client):
        client.send(json.dumps({"type": "hello", "frame": "l60_mrpt",
                                "src": "l60_bridge"}))
        snap = STATE.snapshot()
        if snap["pose"]:
            client.send(json.dumps(snap["pose"]))

    global WS
    ws = WS = WSServer(int(cfg["WS_PORT"]),
                  token=cfg["WS_TOKEN"] or None,
                  on_text=on_ws_text, on_connect=on_ws_connect)
    ws.start()

    threading.Thread(target=mrpt_loop, args=(cfg, mqtt, ws),
                     daemon=True, name="mrpt").start()
    threading.Thread(target=mqtt.run, daemon=True, name="mqtt").start()
    threading.Thread(target=ctrl.run, daemon=True, name="everest" if everest_mode else "tuya").start()

    if everest_mode:
        log("bridge up [EVEREST_MODE]: ws :%s -> %s:%s (everest) + :%s (mrpt viewer-only), mqtt %s:%s prefix %s/"
            % (cfg["WS_PORT"], cfg["L60_HOST"], cfg["EVEREST_PORT"], cfg["MRPT_PORT"],
               cfg["MQTT_HOST"], cfg["MQTT_PORT"], cfg["MQTT_PREFIX"]))
    else:
        log("bridge up: ws :%s -> %s:%s (mrpt) + :%s (tuya), mqtt %s:%s prefix %s/"
            % (cfg["WS_PORT"], cfg["L60_HOST"], cfg["MRPT_PORT"], cfg["TUYA_PORT"],
               cfg["MQTT_HOST"], cfg["MQTT_PORT"], cfg["MQTT_PREFIX"]))
    n = 0
    while True:  # link tick every 20 s, watchdog heartbeat on stdout every 60 s
        snap = STATE.snapshot()
        link, changed = STORE.link_tick(link_alive(snap))
        if changed:
            log("link: vacuum %s (last seen %s)" % (link["state"].upper(), link["last_seen"]))
        mqtt.publish("link", link, retain=True)
        try:
            if STORE.refresh_hotspots():          # also while the vac is offline (card status)
                log("nogo: hotspot layer updated (%d away zone(s))" % len(STORE.nogo.get("away_zones", [])))
                mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
        except Exception as e:  # noqa: BLE001
            log("nogo: hotspot refresh failed: %s" % e)
        b = snap["batt"]
        try:
            with STATE.lock:
                mf = STATE.batt_fresh()
            # live MRPT/Everest level first: DP163 sticks at 100, which the failsafe reads as "charging"
            bl = round(b["level"] * 100) if (b and mf) else (int(snap["dps"]["163"]) if "163" in snap["dps"] else (round(b["level"] * 100) if b else None))
        except (TypeError, ValueError):
            bl = None
        # only a MAP-frame pose is evidence of "off the dock"; the device's own docked signal
        # (everest cmd=400 ChargeState or recording: on-station / CHARGING) overrides everything
        dk = is_docked()
        check_start_watch(time.time(), cfg, snap, dk, bl, mqtt)
        FAILSAFE.dock = (lambda d: (d["x"], d["y"]))(map_dock())
        act, fs = FAILSAFE.tick(time.time(), snap["pose"] if is_map_pose(snap["pose"]) else None, bl,
                                ",".join(snap["mode"] or []), (snap["mrpt_ok"] or snap["parked"]) and snap["tuya_ok"], docked=dk)
        if act == "dock":
            log("FAILSAFE: idle off the dock since %s at %s, batt %s -> sending DOCK (try %d)"
                % (fs["idle_since"], fs["pose"], bl, fs["tries"]))
            ctrl.handle_command("dock", "1")
            mqtt.publish("failsafe/event", fs, retain=False)
        mqtt.publish("failsafe", fs, retain=True)
        if n % 3 == 0:
            log("hb mode=%s mrpt=%s parked=%s ctrl=%s link=%s ws_clients=%d pose=%s tail=%s"
                % ("everest" if everest_mode else "tuya", snap["mrpt_ok"], snap["parked"], snap["tuya_ok"],
                   link["state"], ws.client_count(), snap["pose"],
                   TAIL.status() if TAIL is not None else None))
            mqtt.publish("nogo", STORE.nogo_snapshot(), retain=True)
        n += 1
        time.sleep(20)


if __name__ == "__main__":
    main()
