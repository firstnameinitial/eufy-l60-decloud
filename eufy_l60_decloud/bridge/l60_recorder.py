#!/usr/bin/env python3
"""l60_recorder.py — Native clean recording + struggle hotspot producer for EVEREST_MODE.

Replaces vendor cloud_cli's .ebag recordings so Home Assistant continues to:
  1. Keep full clean history + paths in vac_cleans.json (map card Cleans list).
  2. Auto-detect struggle hotspots (dwell, shuffle, positioned device faults,
     relocate/go-home failures) in vac_hotspots.json via l60_bag.py --pipeline.
  3. Automatically build and push away-only no-go zones to avoid repeated problem spots.

Output files live alongside historical decoded .ebag JSONs in /share/l60/vac_bags/
as E<YYYY-MM-DDTHH-MM-SS>_everest.json using l60_bag.py's exact v2 schema, so
l60_bag.pipeline() aggregates historical .ebag archives and new native Everest
recordings seamlessly with zero schema divergence.
"""
import json
import math
import os
import threading
import time

import l60_bag as B
import everest_proto as EP


# Map everest WorkingMode -> l60_bag clean mode string
def _clean_mode(wmode):
    if wmode in (30, 31):
        return "zones"
    if wmode in (25, 26):
        return "rooms"
    if wmode == 6:
        return "spot"
    return "auto"


class CleanRecorder:
    """Records active cleans from EverestSide cmd=400 / cmd=80 / cmd=81 frames."""

    def __init__(self, bags_dir="/share/l60/vac_bags", www_dir="/config/www/l60",
                 l60_dir="/config/l60", dock_fn=None, on_pipeline_done=None, log=print):
        self.bags_dir = bags_dir
        self.www_dir = www_dir
        self.l60_dir = l60_dir
        self.dock_fn = dock_fn
        self.on_pipeline_done = on_pipeline_done
        self.log = log
        self._lock = threading.Lock()
        self._pipe_lock = threading.Lock()
        self._session = None
        self._last_pose = None       # (t, x, y, phi)
        self._last_fault = 0
        self._expect = None          # (mode, time) named by the command that starts the next clean

    def _dock_xy(self):
        if self.dock_fn:
            try:
                d = self.dock_fn()
                return [round(float(d["x"]), 3), round(float(d["y"]), 3)]
            except Exception:
                pass
        return list(B.DOCK_DEFAULT[:2])

    def on_pose(self, ts, x, y, phi=0.0):
        """Record a map-frame pose from everest-server cmd=80."""
        rx, ry = round(float(x), 3), round(float(y), 3)
        with self._lock:
            self._last_pose = (ts, rx, ry, float(phi))
            s = self._session
            if s is None or s["paused"]:
                return
            self._append_pose_locked(s, ts, rx, ry, pen_up_hint=s["pen_break"])
            s["pen_break"] = False

    def _append_pose_locked(self, s, ts, rx, ry, pen_up_hint=False):
        poses = s["poses"]
        path = s["path"]
        # Keep periodic samples even while stationary (>= 4 s) so l60_bag.detect_struggle
        # accurately measures dwell duration; drop sub-centimetre bursts within 4 s.
        if poses:
            pt, px, py = poses[-1]
            dist = math.hypot(rx - px, ry - py)
            if dist < 0.01 and ts - pt < 4.0:
                return
        poses.append((ts, rx, ry))
        if not path:
            pen_up = 1
        else:
            dist = math.hypot(rx - path[-1][1], ry - path[-1][2])
            if dist < 0.03 and not pen_up_hint:
                return
            pen_up = 1 if (pen_up_hint or dist > 0.6) else 0
        path.append([ts, rx, ry, "clean", pen_up])
        if len(poses) > 40000:
            del poses[:-30000]
        if len(path) > 20000:
            del path[:-15000]

    def on_clear_pose(self, ts):
        with self._lock:
            if self._session is not None:
                self._session["pen_break"] = True

    def expect_mode(self, mode):
        """Name the next clean. A room clean reports the same WorkingMode as an auto clean,
        so only the command that started it can tell them apart. None forgets the hint."""
        with self._lock:
            self._expect = (mode, time.time()) if mode else None

    def _start_mode(self, wmode):
        mode, hint, self._expect = _clean_mode(wmode), self._expect, None
        return hint[0] if mode == "auto" and hint and time.time() - hint[1] < 120 else mode

    def on_work_status(self, ts, ws):
        """Feed decoded cmd=400 DeviceMapIDWorkStatusInfo (every ~5 s)."""
        state = ws["state"]
        wmode = ws["working_mode"]
        batt = ws["battery"]
        real_fault = ws["real_fault"]
        eufy_code = ws.get("eufy_fault_code", 0)
        fault_name = ws.get("fault_name", "EXCEPTION_NONE")
        is_prompt = ws.get("fault_is_prompt", False)
        docked = ws["docked"]

        to_finalize = None
        with self._lock:
            s = self._session
            active_now = state in ("cleaning", "spot")
            returning_now = state == "returning"
            paused_now = state == "paused"
            ended_now = state in ("docked", "charging", "idle")

            # 1. Start a new clean session on entering cleaning/spot
            if active_now and s is None:
                dock = self._dock_xy()
                s = {
                    "start": ts,
                    "mode": self._start_mode(wmode),
                    "dock": dock,
                    "home_at": None,
                    "fault_state": False,
                    "paused": False,
                    "pause_t0": None,
                    "pause_windows": [],
                    "pen_break": True,
                    "batt_start": batt,
                    "batt_end": batt,
                    "clean_s": ws.get("clean_time") or 0,
                    "area_m2": ws.get("clean_size") or 0.0,
                    "poses": [],
                    "path": [],
                    "events": [{"t": ts, "kind": "undocked", "name": "left dock"}],
                    "battery": [[round(ts, 1), batt]] if batt is not None else [],
                }
                self._session = s
                self.log("recorder: started native clean session (mode=%s, batt=%s%%)" % (s["mode"], batt))

            # 2. Update ongoing session
            if s is not None:
                if batt is not None:
                    s["batt_end"] = batt
                    if not s["battery"] or ts - s["battery"][-1][0] >= 30:
                        s["battery"].append([round(ts, 1), batt])
                if ws.get("clean_time"):
                    s["clean_s"] = ws["clean_time"]
                if ws.get("clean_size"):
                    s["area_m2"] = ws["clean_size"]
                if active_now and s["mode"] == "auto":
                    m = _clean_mode(wmode)
                    if m != "auto":
                        s["mode"] = m
                if returning_now and s["home_at"] is None:
                    s["home_at"] = ts
                if paused_now and not s["paused"]:
                    s["paused"] = True
                    s["pause_t0"] = ts
                elif not paused_now and s["paused"]:
                    s["paused"] = False
                    if s["pause_t0"] is not None:
                        s["pause_windows"].append((s["pause_t0"], ts))
                        s["pause_t0"] = None
                    # Refresh last_pose timestamp on resume so pause duration isn't billed as dwell
                    if self._last_pose is not None:
                        _, lx, ly, lphi = self._last_pose
                        self._last_pose = (ts, lx, ly, lphi)

                # Stationary-dwell heartbeat: while actively cleaning (not paused, not docked),
                # if everest stops emitting cmd=80 because the vac is wedged/stuck in place,
                # record the current pose so l60_bag.detect_struggle catches dwell >= 25 s.
                if active_now and not docked and self._last_pose is not None:
                    lt, lx, ly, _lphi = self._last_pose
                    if ts - lt >= 4.5 and (not s["poses"] or ts - s["poses"][-1][0] >= 4.5):
                        if math.hypot(lx - s["dock"][0], ly - s["dock"][1]) >= B.DOCK_R:
                            s["poses"].append((ts, lx, ly))

                # Record real device faults / struggle prompts with current map-frame pose
                if real_fault and real_fault != self._last_fault:
                    s["fault_state"] = True
                    px = py = None
                    if self._last_pose is not None and not docked:
                        px, py = self._last_pose[1], self._last_pose[2]
                    ev_kind = "prompt" if is_prompt else "error"
                    if eufy_code in (7031, 7033, 76):
                        ev_kind = "go_home_failed"
                    elif eufy_code in (7020, 7021):
                        ev_kind = "relocate_failed"
                    ev = {
                        "t": ts, "kind": ev_kind, "code": eufy_code,
                        "everest_code": real_fault, "name": fault_name,
                        "x": px, "y": py, "via": "everest",
                    }
                    s["events"].append(ev)
                    self.log("recorder: fault %s (everest=%d, eufy=%d) at (%s,%s)"
                             % (fault_name, real_fault, eufy_code, px, py))

                # 3. End session when returned to dock/charging/idle
                if ended_now:
                    ended_by = "charging" if docked else "standby"
                    if docked:
                        s["events"].append({"t": ts, "kind": "docked", "name": "on dock"})
                    to_finalize = (s, ts, ended_by)
                    self._session = None

            self._last_fault = real_fault

        if to_finalize is not None:
            self._finalize(*to_finalize)

    def _finalize(self, s, end_ts, ended_by):
        dur = end_ts - s["start"]
        if dur < 10 and len(s["poses"]) < 2 and not s["fault_state"]:
            self.log("recorder: ignoring trivial session (%.1fs, %d poses)" % (dur, len(s["poses"])))
            return None

        s0, e0 = s["start"], end_ts
        dock = s["dock"]
        tag = time.strftime("E%Y-%m-%dT%H-%M-%S", time.localtime(s0))
        cid = "%s#1" % tag
        seg = s["path"]
        dist = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(seg, seg[1:]))
        far = max((math.hypot(p[1] - dock[0], p[2] - dock[1]) for p in seg), default=0.0)

        oc = {
            "id": cid,
            "start": round(s0, 1),
            "end": round(e0, 1),
            "at": B._iso(s0),
            "duration_s": round(e0 - s0),
            "mode": s["mode"],
            "home_at": round(s["home_at"], 1) if s["home_at"] else None,
            "ended_by": ended_by,
            "fault_state": s["fault_state"],
            "clean_s": s["clean_s"] or round(e0 - s0),
            "area_m2": s["area_m2"],
            "finish": "exception" if s["fault_state"] else ("completed" if ended_by == "charging" else "manual"),
            "rec_mode": s["mode"],
            "batt_start": s["batt_start"],
            "batt_end": s["batt_end"],
            "dist_m": round(dist, 2),
            "max_from_dock_m": round(far, 2),
            "n_points": len(seg),
            "path": [[round(p[0] - s0, 1), round(p[1], 2), round(p[2], 2), p[3], p[4]] for p in seg],
        }

        # Run l60_bag.py's exact motion struggle heuristics (dwell + shuffle), excluding owner pauses
        struggles = B.detect_struggle(s["poses"], oc, dock)
        pws = list(s["pause_windows"])
        if s["paused"] and s["pause_t0"] is not None:
            pws.append((s["pause_t0"], e0))
        if pws:
            def _in_pause(ev):
                if ev.get("struggle") != "dwell":
                    return False
                et0 = ev.get("t") or 0
                et1 = et0 + (ev.get("dur_s") or 0)
                return any(et0 < p1 and et1 > p0 for p0, p1 in pws)
            struggles = [ev for ev in struggles if not _in_pause(ev)]
        events = list(s["events"]) + struggles
        events.sort(key=lambda e: e.get("t") or 0)
        for e in events:
            if e.get("t"):
                e["at"] = B._iso(e["t"])
                e["clean"] = cid
                e.setdefault("x", None)
                e.setdefault("y", None)

        ev_kinds = ("error", "warn", "prompt", "go_home_failed", "relocate_failed", "struggle")
        oc["n_events"] = len([e for e in events if e["kind"] in ev_kinds])
        oc["kinds"] = sorted({e.get("struggle") or e["kind"] for e in events
                              if e["kind"] in ("error", "warn", "go_home_failed", "relocate_failed", "struggle")})

        doc = {
            "v": B.VERSION,
            "bag": tag + "_everest",
            "src": "everest",
            "decoded_at": round(time.time()),
            "start": round(s0, 1),
            "end": round(e0, 1),
            "start_at": B._iso(s0),
            "end_at": B._iso(e0),
            "frame": "device map frame, metres (x right, y up) = vacuum_map.json = cmd72 virwalls",
            "dock": dock,
            "cleans": [oc],
            "events": events,
            "battery": s["battery"],
        }

        os.makedirs(self.bags_dir, exist_ok=True)
        out_path = os.path.join(self.bags_dir, tag + "_everest.json")
        tmp_path = out_path + ".tmp"
        with open(tmp_path, "w") as f:
            json.dump(doc, f, separators=(",", ":"))
        os.replace(tmp_path, out_path)
        self.log("recorder: saved %s (%ds, %.1fm, %d pts, %d struggles, %d events)"
                 % (os.path.basename(out_path), oc["duration_s"], oc["dist_m"],
                    oc["n_points"], len(struggles), oc["n_events"]))

        # Run l60_bag.pipeline() asynchronously so vac_cleans.json + vac_hotspots.json +
        # faults.json + auto-avoid no-go zones update immediately without blocking EverestSide.
        threading.Thread(target=self._run_pipeline, daemon=True, name="bag-pipeline").start()
        return out_path

    def _run_pipeline(self):
        with self._pipe_lock:
            try:
                B.pipeline(self.bags_dir, self.www_dir, self.l60_dir, force=False, log=self.log)
            except Exception as e:  # noqa: BLE001
                self.log("recorder: pipeline failed: %s" % e)
                return
            if self.on_pipeline_done:
                try:
                    self.on_pipeline_done()
                except Exception as e:  # noqa: BLE001
                    self.log("recorder: post-pipeline callback failed: %s" % e)


def _selftest():
    import tempfile
    import l60_store

    td = tempfile.mkdtemp()
    bags = os.path.join(td, "bags")
    www = os.path.join(td, "www")
    l60 = os.path.join(td, "l60")
    os.makedirs(bags); os.makedirs(www); os.makedirs(l60)
    # Minimal vacuum_map.json with one room polygon
    json.dump({"rooms": [{"name": "Living Room", "polygon": [[-10, -10], [10, -10], [10, 10], [-10, 10]]}]},
              open(os.path.join(www, "vacuum_map.json"), "w"))

    store = l60_store.Store(l60, www, log=lambda m: None)
    store.set_profile("away")
    store.nogo_mark(True, store.push_snapshot()[1])
    assert not store.needs_push()

    done_ev = threading.Event()
    rec = CleanRecorder(bags_dir=bags, www_dir=www, l60_dir=l60,
                        dock_fn=lambda: {"x": 0.0, "y": 0.0},
                        on_pipeline_done=lambda: (store.refresh_hotspots(force=True), done_ev.set()),
                        log=lambda m: None)

    def run_synthetic_clean(base_t):
        done_ev.clear()
        ws_clean = {"state": "cleaning", "working_mode": 30, "battery": 95, "docked": False,
                    "real_fault": 0, "eufy_fault_code": 0, "fault_name": "EXCEPTION_NONE", "fault_is_prompt": False,
                    "clean_time": 0, "clean_size": 0.0}
        rec.on_work_status(base_t, ws_clean)
        # Drive out from dock to (2.0, -3.0)
        for i in range(1, 10):
            rec.on_pose(base_t + i * 2, i * 0.25, -i * 0.33)
        # Dwell for 30s at (2.0, -3.0) via stationary work_status ticks (no cmd=80 motion)
        for k in range(6):
            rec.on_work_status(base_t + 25 + k * 5, dict(ws_clean, clean_time=25 + k * 5))
        # Owner pause for 40s at (2.5, -3.0) -> MUST NOT trigger a dwell hotspot!
        rec.on_pose(base_t + 60, 2.5, -3.0)
        ws_pause = dict(ws_clean, state="paused", working_mode=31)
        for k in range(8):
            rec.on_work_status(base_t + 65 + k * 5, ws_pause)
        # Resume and do 6 direction reversals (shuffle) around (-1.5, -2.0)
        rec.on_work_status(base_t + 110, ws_clean)
        for k in range(8):
            rec.on_pose(base_t + 112 + k * 3, -1.5 + (0.25 if k % 2 == 0 else -0.25), -2.0)
        # Trigger LEFT_BUMPER_STUCK (everest 510 -> eufy 4111) at (0.5, -4.0)
        rec.on_pose(base_t + 140, 0.5, -4.0)
        ws_fault = dict(ws_clean, real_fault=510, eufy_fault_code=4111, fault_name="LEFT_BUMPER_STUCK",
                        clean_time=145, clean_size=6.2)
        rec.on_work_status(base_t + 145, ws_fault)
        # Return & dock
        rec.on_work_status(base_t + 150, dict(ws_clean, state="returning", working_mode=5))
        rec.on_work_status(base_t + 170, dict(ws_clean, state="docked", working_mode=0, docked=True, battery=90))
        assert done_ev.wait(timeout=5.0), "pipeline did not finish"

    # Run two cleans so all 3 real struggle spots hit count=2 -> default_avoid=True!
    run_synthetic_clean(1798500000.0)
    run_synthetic_clean(1798503600.0)

    cleans = json.load(open(os.path.join(www, "vac_cleans.json")))["cleans"]
    assert len(cleans) == 2, len(cleans)
    hs = json.load(open(os.path.join(www, "vac_hotspots.json")))["hotspots"]
    # Expect exactly 3 hotspots (dwell, shuffle, bump) — NOT the paused spot at (2.5, -3.0)!
    assert len(hs) == 3, hs
    for h in hs:
        assert h["count"] == 2 and h["default_avoid"] is True, h
        assert h["room"] == "Living Room", h
    # Store in away mode must automatically queue all 3 as active no-go zones!
    assert store.needs_push(), "expected Store.needs_push() after auto hotspots reached count=2"
    zones, _sig, _w, _m = store.push_snapshot()
    assert len(zones) == 3, zones
    print("l60_recorder selftest OK (3 auto-avoid hotspots clustered & queued for cmd=72)")


if __name__ == "__main__":
    _selftest()
