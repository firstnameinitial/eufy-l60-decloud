#!/usr/bin/env python3
"""l60_store.py — persistent Home Assistant host state for the L60 bridge.

Maintains durable state across bridge restarts, vacuum reboots, and offline periods:

1. LINK — tracks vacuum reachability separately from the bridge MQTT LWT, published
   retained as JSON for binary_sensor.l60_link.

2. FAULT JOURNAL — logs each new fault stamped with the current map-frame pose,
   battery level, and mode. Faults raised without a valid map pose keep position null.

3. NO-GO STORE — canonical set of forbidden zones. Because both cmd=72 and DP170
   replace the full zone list, every update re-pushes the complete effective set.
   Edits made while offline stay `pending` and flush on reconnect.

4. NO-GO PROFILE — two layers: permanent `zones` (always active) and `away_zones`
   derived from struggle hotspots (`vac_hotspots.json`, enabled when `profile == "away"`
   and event count >= 2, with per-hotspot overrides). Pushes only when `effective_zones()`
   changes or is pending.

Files: <L60_DIR>/faults.json, <L60_DIR>/nogo.json, <L60_DIR>/link.json (source of truth) and
read-only mirrors <WWW>/vac_faults.json + vac_nogo.json for the map card (fetched like
vacuum_map.json). Dependency-free, stdlib only.
"""
import hashlib
import json
import os
import threading
import time

FAULT_MAX = 300
FAULT_REPEAT_S = 600          # the same code set within 10 min and 0.5 m is the same incident
FAULT_REPEAT_M = 0.5
IGNORE = {"EXCEPTION_NONE", "", "none"}


def _iso(t):
    return time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(t)) if t else None


class Store:
    def __init__(self, data_dir, www_dir, log=print, mirror=True):
        self.dir = data_dir
        self.www = www_dir
        os.makedirs(self.dir, exist_ok=True)
        if self.www:
            os.makedirs(self.www, exist_ok=True)
        self.log = log
        self.lock = threading.Lock()
        self.faults = self._load("faults.json", [])
        self.nogo = self._load("nogo.json", {"map_id": 1, "zones": [], "walls": [],
                                             "pending": False, "synced_at": None})
        self.link = self._load("link.json", {"last_seen": None, "offline_since": None})
        self._last_codes = None
        self._faults_mtime = self._mtime("faults.json")
        n = self.nogo
        n.setdefault("profile", "home")
        n.setdefault("hotspot_avoid", {})
        n.setdefault("hotspot_quad", {})     # user-edited outline per spot
        n.setdefault("away_zones", [])
        if "pushed_sig" not in n:              # upgrade: assume the device holds what we last sent
            n["pushed_sig"] = self._sig(self.effective_zones())
        self._hs_mtime = None
        if mirror:
            self._mirror()

    # ---- persistence -------------------------------------------------------------------
    def _mtime(self, name):
        try:
            return os.path.getmtime(os.path.join(self.dir, name))
        except OSError:
            return None

    def _sync_faults(self):
        """Another process (l60_bag.py --pipeline) may have imported faults: re-read before a write."""
        m = self._mtime("faults.json")
        if m is not None and m != self._faults_mtime:
            self.faults = self._load("faults.json", self.faults)
            self._faults_mtime = m

    def _load(self, name, default):
        try:
            with open(os.path.join(self.dir, name)) as f:
                return json.load(f)
        except (OSError, ValueError):
            return default

    def _save(self, name, obj, mirror=None):
        path = os.path.join(self.dir, name)
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(obj, f, separators=(",", ":"))
        os.replace(tmp, path)
        if name == "faults.json":
            self._faults_mtime = self._mtime(name)
        if mirror and os.path.isdir(self.www):
            mp = os.path.join(self.www, mirror)
            try:
                with open(mp + ".tmp", "w") as f:
                    json.dump(obj, f, separators=(",", ":"))
                os.replace(mp + ".tmp", mp)
            except OSError as e:
                self.log("store: mirror %s failed: %s" % (mirror, e))

    def _mirror(self):
        try:
            self._save("faults.json", self.faults, "vac_faults.json")
            self._save("nogo.json", self.nogo, "vac_nogo.json")
        except OSError as e:
            self.log("store: initial save failed: %s" % e)

    # ---- link ---------------------------------------------------------------------------
    def link_tick(self, reachable, grace_s=180):
        """Call periodically. Returns (payload, changed) — publish retained when changed."""
        now = time.time()
        with self.lock:
            prev_online = self.link.get("offline_since") is None and self.link.get("last_seen") is not None
            if reachable:
                self.link["last_seen"] = now
                self.link["offline_since"] = None
            elif self.link.get("offline_since") is None:
                ls = self.link.get("last_seen") or 0
                if now - ls > grace_s:
                    self.link["offline_since"] = ls or now
            online = self.link.get("offline_since") is None and self.link.get("last_seen") is not None
            changed = online != prev_online
            try:
                self._save("link.json", self.link)
            except OSError:
                pass
            return self.link_payload(), changed

    def link_payload(self):
        ls, off = self.link.get("last_seen"), self.link.get("offline_since")
        return {"state": "online" if (ls and off is None) else "offline",
                "last_seen": _iso(ls), "offline_since": _iso(off)}

    # ---- faults -------------------------------------------------------------------------
    def record_fault(self, codes, pose, batt, mode):
        """Journal a NEW exception set. Returns the entry, or None when it is a repeat/clear."""
        codes = [c for c in (codes or []) if c not in IGNORE]
        if not codes:
            self._last_codes = None
            return None
        now = time.time()
        x = y = yaw = None
        if pose and pose.get("x") is not None and not (pose["x"] == 0 and pose["y"] == 0):
            x, y, yaw = round(pose["x"], 3), round(pose["y"], 3), round(pose.get("yaw") or 0, 4)
        with self.lock:
            self._sync_faults()
            if self.faults:
                last = self.faults[-1]
                same = sorted(last["codes"]) == sorted(codes)
                near = (x is None or last.get("x") is None
                        or ((last["x"] - x) ** 2 + (last["y"] - y) ** 2) ** 0.5 < FAULT_REPEAT_M)
                if same and near and now - last["t"] < FAULT_REPEAT_S:
                    last["seen"] = now
                    last["count"] = last.get("count", 1) + 1
                    self._save("faults.json", self.faults, "vac_faults.json")
                    return None
            e = {"id": "f%d" % int(now * 1000), "t": now, "at": _iso(now), "seen": now, "count": 1,
                 "codes": codes, "x": x, "y": y, "yaw": yaw,
                 "batt": batt, "mode": mode, "src": "mrpt303"}
            self.faults.append(e)
            del self.faults[:-FAULT_MAX]
            self._save("faults.json", self.faults, "vac_faults.json")
            return e

    def dismiss_fault(self, fid):
        with self.lock:
            self._sync_faults()
            n = len(self.faults)
            self.faults = [f for f in self.faults if f["id"] != fid]
            self._save("faults.json", self.faults, "vac_faults.json")
            return len(self.faults) != n

    def import_faults(self, entries):
        """Merge historical faults (from the on-device harvester), de-duplicated by (t, codes)."""
        with self.lock:
            self._sync_faults()
            have = {(round(f["t"]), tuple(f["codes"])) for f in self.faults}
            added = 0
            for e in entries:
                k = (round(e["t"]), tuple(e["codes"]))
                if k in have:
                    continue
                e.setdefault("id", "h%d" % int(e["t"] * 1000))
                e.setdefault("at", _iso(e["t"])); e.setdefault("count", 1); e.setdefault("seen", e["t"])
                self.faults.append(e); have.add(k); added += 1
            self.faults.sort(key=lambda f: f["t"])
            del self.faults[:-FAULT_MAX]
            self._save("faults.json", self.faults, "vac_faults.json")
            return added

    # ---- no-go --------------------------------------------------------------------------
    def nogo_add(self, quad, label="", src="manual"):
        now = time.time()
        z = {"id": "z%d" % int(now * 1000), "quad": [[round(float(a), 3), round(float(b), 3)] for a, b in quad],
             "label": label, "src": src, "created": _iso(now)}
        with self.lock:
            self.nogo["zones"].append(z)
            self.nogo["pending"] = True
            self._save("nogo.json", self.nogo, "vac_nogo.json")
        return z

    def nogo_remove(self, zid):
        with self.lock:
            n = len(self.nogo["zones"])
            self.nogo["zones"] = [z for z in self.nogo["zones"] if z["id"] != zid]
            if len(self.nogo["zones"]) != n:
                self.nogo["pending"] = True
            self._save("nogo.json", self.nogo, "vac_nogo.json")
            return len(self.nogo["zones"]) != n

    def nogo_clear(self):
        with self.lock:
            self.nogo["zones"] = []
            self.nogo["walls"] = []
            self.nogo["pending"] = True
            self._save("nogo.json", self.nogo, "vac_nogo.json")

    def nogo_mark(self, synced, sig=None):
        with self.lock:
            if synced:
                self.nogo["pending"] = False
                self.nogo["synced_at"] = _iso(time.time())
                if sig is not None:
                    self.nogo["pushed_sig"] = sig
                    self.nogo["pushed_profile"] = self.nogo.get("profile")
                    self.nogo["pushed_away"] = self._away_on_count()
            else:
                self.nogo["pending"] = True
            self._save("nogo.json", self.nogo, "vac_nogo.json")

    def nogo_snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.nogo))

    # ---- profile (home / away) + hotspot layer ----------------------------------------------
    @staticmethod
    def _sig(zones):
        return hashlib.sha1(json.dumps([z["quad"] for z in zones], sort_keys=True).encode()).hexdigest()[:16]

    def _away_on_count(self):
        if self.nogo.get("profile") != "away":
            return 0
        return len([a for a in self.nogo.get("away_zones", []) if a.get("on")])

    def effective_zones(self):
        """What DP170 must hold right now: permanent zones (+ enabled hotspot squares when away)."""
        n = self.nogo
        out = list(n.get("zones", []))
        if n.get("profile") == "away":
            out += [a for a in n.get("away_zones", []) if a.get("on")]
        return out

    def needs_push(self):
        with self.lock:
            if self.nogo.get("pending"):
                return True
            return self._sig(self.effective_zones()) != self.nogo.get("pushed_sig")

    def push_snapshot(self):
        """(effective zones, their signature, walls, map_id) under one lock — what _nogo_push sends."""
        with self.lock:
            z = json.loads(json.dumps(self.effective_zones()))
            return z, self._sig(z), list(self.nogo.get("walls", [])), int(self.nogo.get("map_id", 1))

    def _rebuild_away(self, hotspots):
        ov = self.nogo.get("hotspot_avoid", {})
        oq = self.nogo.get("hotspot_quad", {})
        away = []
        for h in hotspots or []:
            if not h.get("quad"):
                continue
            on = ov.get(h["id"], bool(h.get("default_avoid")))
            away.append({"id": "a_" + h["id"], "hid": h["id"], "quad": oq.get(h["id"]) or h["quad"], "on": bool(on),
                         "label": (h.get("room") or "hotspot"), "count": h.get("count", 0),
                         "src": "hotspot:" + h["id"]})
        self.nogo["away_zones"] = away

    # ---- MANUAL hotspots -----------------------------------------------------------------
    # User-marked problem spots where the device may not raise an error code. Source of
    # truth: <L60_DIR>/manual_hotspots.json [{id:"mh..",x,y,radius,label,avoid_when_away,t}].
    # They are merged into the hotspot list on every refresh (and into vac_hotspots.json by
    # l60_bag.py --pipeline), so a regeneration from the bags never drops them.
    def manual_hotspots(self):
        hs = self._load("manual_hotspots.json", [])
        return [h for h in hs if isinstance(h, dict) and h.get("id")] if isinstance(hs, list) else []

    def manual_add(self, x, y, radius=0.6, label="", avoid=True, quad=None):
        x, y, radius = float(x), float(y), max(0.2, min(2.0, float(radius or 0.6)))
        with self.lock:
            hs = self.manual_hotspots()
            hid = "mh%d" % int(time.time())
            while any(h["id"] == hid for h in hs):
                hid += "b"
            hs.append({"id": hid, "x": round(x, 3), "y": round(y, 3), "radius": round(radius, 2),
                       "label": str(label or "")[:80], "avoid_when_away": bool(avoid),
                       "t": round(time.time())})
            self._save("manual_hotspots.json", hs)
            if quad:
                self.nogo.setdefault("hotspot_quad", {})[hid] = quad
        self.refresh_hotspots(force=True)
        return hid

    def manual_remove(self, hid):
        with self.lock:
            hs = self.manual_hotspots()
            keep = [h for h in hs if h["id"] != hid]
            if len(keep) == len(hs):
                return False
            self._save("manual_hotspots.json", keep)
            self.nogo.get("hotspot_avoid", {}).pop(str(hid), None)
            self.nogo.get("hotspot_quad", {}).pop(str(hid), None)
        self.refresh_hotspots(force=True)
        return True

    def hotspot_remove(self, hid):
        """Remove a manual spot or persistently hide a recording-derived spot.

        Recording IDs survive pipeline rebuilds. Keep their tombstones in the canonical
        no-go store so a history refresh cannot silently re-enable a deleted avoid zone.
        The original cleaning recordings remain untouched.
        """
        hid = str(hid)
        if self.manual_remove(hid):
            return True
        with self.lock:
            hidden = set(self.nogo.get("hidden_hotspots", []))
            if hid in hidden:
                return True
            hs = self.nogo.get("hotspots", [])
            if not any(h.get("id") == hid for h in hs):
                return False
            hidden.add(hid)
            self.nogo["hidden_hotspots"] = sorted(hidden)
            self.nogo.setdefault("hidden_at", {})[hid] = time.time()
            self.nogo.get("hotspot_avoid", {}).pop(hid, None)
            self.nogo.get("hotspot_quad", {}).pop(hid, None)
            hs = [h for h in hs if h.get("id") != hid]
            self.nogo["hotspots"] = hs
            self._rebuild_away(hs)
            self._save("nogo.json", self.nogo, "vac_nogo.json")
        self.refresh_hotspots(force=True)
        return True

    def refresh_hotspots(self, force=False):
        """Pick up a new vac_hotspots.json and/or manual_hotspots.json (mtime-gated, cheap).
        True when the away layer changed."""
        path = os.path.join(self.www, "vac_hotspots.json")
        try:
            m = os.path.getmtime(path)
        except OSError:
            m = None
        mm = self._mtime("manual_hotspots.json")
        if m is None and mm is None:
            return False
        if not force and (m, mm) == self._hs_mtime:
            return False
        self._hs_mtime = (m, mm)
        hs = []
        if m is not None:
            try:
                with open(path) as f:
                    hs = json.load(f).get("hotspots", [])
            except (OSError, ValueError):
                return False
        # the file may already carry manual entries (pipeline merge) — the manual store wins
        hs = [h for h in hs if not h.get("manual")] + [manual_to_hotspot(h) for h in self.manual_hotspots()]
        with self.lock:
            # Deleted spots: a tombstone holds only until the robot struggles
            # there again after the deletion; tombstones for spots that left the history are pruned,
            # so the list cannot grow without bound.
            hidden = set(self.nogo.get("hidden_hotspots", []))
            hat = self.nogo.setdefault("hidden_at", {})
            now = time.time()
            for hid in hidden:
                hat.setdefault(hid, now)
            ids = {h.get("id") for h in hs}
            back = {h["id"] for h in hs if h.get("id") in hidden and float(h.get("last") or 0) > hat.get(h["id"], now)}
            for hid in back:
                self.log("hotspot %s returned: new trouble there after it was deleted" % hid)
            hidden = {hid for hid in hidden if hid in ids and hid not in back}
            self.nogo["hidden_hotspots"] = sorted(hidden)
            self.nogo["hidden_at"] = {k: v for k, v in hat.items() if k in hidden}
            hs = [h for h in hs if h.get("id") not in hidden]
            before = json.dumps(self.nogo.get("away_zones", []), sort_keys=True)
            self._rebuild_away(hs)
            self.nogo["hotspots"] = hs
            changed = json.dumps(self.nogo["away_zones"], sort_keys=True) != before
            self._save("nogo.json", self.nogo, "vac_nogo.json")
            return changed

    def set_profile(self, profile):
        p = str(profile).strip().strip('"').lower()
        profile = "away" if p in ("away", "not_home", "off", "0") else "home"
        with self.lock:
            changed = self.nogo.get("profile") != profile
            self.nogo["profile"] = profile
            if changed or not self.nogo.get("profile_at"):
                self.nogo["profile_at"] = _iso(time.time())
            self._save("nogo.json", self.nogo, "vac_nogo.json")
            return changed

    def hotspot_quad(self, hid, quad):
        """User moved/resized a spot's box. Kept apart from the spot itself, so a pipeline rebuild
        of vac_hotspots.json cannot undo it. False = no such spot."""
        with self.lock:
            hid = str(hid)
            if not any(h.get("id") == hid for h in self.nogo.get("hotspots", [])):
                return False
            self.nogo.setdefault("hotspot_quad", {})[hid] = quad
            self._rebuild_away(self.nogo.get("hotspots", []))
            self._save("nogo.json", self.nogo, "vac_nogo.json")
            return True

    def hotspot_avoid(self, hid, on):
        with self.lock:
            self.nogo.setdefault("hotspot_avoid", {})[str(hid)] = bool(on)
            self._rebuild_away(self.nogo.get("hotspots", []))
            self._save("nogo.json", self.nogo, "vac_nogo.json")


class Failsafe:
    """Send the vacuum home when it has been sitting off the dock and idle for too long.

    Acts only on POSITIVE off-dock evidence: a real pose (not the 0,0 reset value) farther than
    DOCK_R from the dock, and no sign of charging (battery not rising). No evidence = no action;
    the link sensor covers the "it is simply gone" case. Pure logic — tick() returns the action.
    """
    DOCK_R = 0.6
    WORKING = ("clean", "mopping", "exploration", "go_dock", "dock", "return", "spot", "sweep", "work", "map")

    def __init__(self, idle_min=60.0, low_batt=20, low_batt_min=5.0, retry_min=20.0, max_tries=3,
                 dock_xy=(0.0, 0.0)):
        self.idle_s, self.low_batt, self.low_s = idle_min * 60, low_batt, low_batt_min * 60
        self.retry_s, self.max_tries, self.dock = retry_min * 60, max_tries, dock_xy
        self.since = None          # off-dock-and-idle since
        self.tries = 0
        self.last_try = None
        self.batt_hist = []        # (t, level) for the charging test
        self.state = "ok"
        self.enabled = True

    def _charging(self, now, batt):
        if batt is None:
            return False
        self.batt_hist.append((now, batt))
        self.batt_hist = [(t, b) for t, b in self.batt_hist if now - t < 900]
        return batt >= 100 or (len(self.batt_hist) > 1 and batt > self.batt_hist[0][1])

    def tick(self, now, pose, batt, mode_str, online, docked=None):
        """-> (action or None, status dict). action == "dock".
        pose MUST be map-frame (the bridge passes None for odometry). docked = the device's own
        signal from the recording (on-station / CHARGING): True always means home."""
        act = None
        charging = self._charging(now, batt) or docked is True
        off = False
        if pose and pose.get("x") is not None and not (pose["x"] == 0 and pose["y"] == 0):
            off = ((pose["x"] - self.dock[0]) ** 2 + (pose["y"] - self.dock[1]) ** 2) ** 0.5 > self.DOCK_R
        working = any(w in (mode_str or "").lower() for w in self.WORKING)
        if not online:
            self.state = "offline"
        elif not off or charging:
            self.since, self.tries, self.last_try = None, 0, None   # home (or charging): fully reset
            self.state = "ok"
        elif working:
            self.since = None                          # busy — keep tries until it is really home
            self.state = "ok" if not self.tries else "returning"
        else:
            if self.since is None:
                self.since = now
            limit = self.low_s if (batt is not None and batt <= self.low_batt) else self.idle_s
            idle_for = now - self.since
            if not self.enabled:
                self.state = "disabled"
            elif idle_for < limit:
                self.state = "watching"
            elif self.tries >= self.max_tries:
                self.state = "failed"       # dock attempts did not get it home -> HA alert
            elif self.last_try is None or now - self.last_try >= self.retry_s:
                self.tries += 1
                self.last_try = now
                self.state = "sent"
                act = "dock"
        return act, {"state": self.state, "enabled": self.enabled, "off_dock": off, "charging": charging,
                     "idle_since": _iso(self.since), "tries": self.tries, "last_try": _iso(self.last_try),
                     "docked": docked,
                     "idle_limit_min": round((self.low_s if (batt is not None and batt <= self.low_batt) else self.idle_s) / 60),
                     "pose": [pose.get("x"), pose.get("y")] if pose else None, "batt": batt}


def manual_to_hotspot(h):
    """manual_hotspots.json entry -> the vac_hotspots.json hotspot shape (+ manual/label)."""
    x, y = float(h["x"]), float(h["y"])
    r = max(0.2, min(2.0, float(h.get("radius", 0.6) or 0.6)))
    t = h.get("t") or 0
    return {"id": str(h["id"]), "x": round(x, 3), "y": round(y, 3), "radius": round(r, 2),
            "count": 0, "cleans": 0, "first": t, "last": t, "last_at": _iso(t),
            "kinds": {"marked": 1}, "room": h.get("label") or "Marked spot",
            "label": h.get("label") or "", "manual": True,
            "default_avoid": bool(h.get("avoid_when_away", True)),
            "quad": square(x, y, 2 * r)}


def clean_quad(q):
    """[[x,y]*4] in map metres, validated and rounded. Raises ValueError/TypeError."""
    if not isinstance(q, (list, tuple)) or len(q) != 4:
        raise ValueError("quad needs 4 corners")
    out = [[round(float(a), 3), round(float(b), 3)] for a, b in q]
    if not all(abs(v) <= 100 for p in out for v in p):      # also rejects NaN
        raise ValueError("quad off the map")
    return out


def square(cx, cy, size):
    h = float(size) / 2.0
    return [[cx - h, cy - h], [cx + h, cy - h], [cx + h, cy + h], [cx - h, cy + h]]


def _selftest():
    import tempfile
    d = tempfile.mkdtemp()
    s = Store(d, d, log=lambda m: None)
    assert s.record_fault(["EXCEPTION_NONE"], None, 50, "idle") is None
    e = s.record_fault(["EXCEPTION_WHEEL_STUCK"], {"x": 1.0, "y": 2.0, "yaw": 0.1}, 50, "clean")
    assert e and e["x"] == 1.0
    assert s.record_fault(["EXCEPTION_WHEEL_STUCK"], {"x": 1.1, "y": 2.0}, 50, "clean") is None
    assert s.faults[-1]["count"] == 2
    z = s.nogo_add(square(1, 2, 1.0), "stuck", "fault:" + e["id"])
    assert s.nogo_snapshot()["pending"] and len(s.nogo["zones"]) == 1
    s.nogo_mark(True); assert not s.nogo["pending"]
    assert s.nogo_remove(z["id"]) and s.nogo["pending"]
    p, _ = s.link_tick(True); assert p["state"] == "online"
    fs = Failsafe(idle_min=60)
    P = {"x": 3.0, "y": 1.0}
    assert fs.tick(0, P, 50, "idle", True)[0] is None
    assert fs.tick(3000, P, 50, "idle", True)[1]["state"] == "watching"
    assert fs.tick(3700, P, 50, "idle", True)[0] == "dock"
    assert fs.tick(3800, P, 50, "go_dock", True)[1]["state"] == "returning"
    assert fs.tick(3900, P, 49, "idle", True)[0] is None            # new idle window starts
    assert fs.tick(3900 + 3700, P, 48, "idle", True)[0] == "dock"   # tries=2
    assert fs.tick(20000, {"x": 0.1, "y": 0.0}, 60, "idle", True)[1]["state"] == "ok" and fs.tries == 0
    assert fs.tick(21000, {"x": 0.0, "y": 0.0}, 40, "idle", True)[0] is None   # 0,0 = no evidence
    # Docked with flat 99-100% battery and drifted odom pose -> never act
    dk = Failsafe(idle_min=60, dock_xy=(0.0, 0.0))
    ODO = {"x": 1.5, "y": -0.5}
    for k in range(0, 20000, 600):
        a, st = dk.tick(k, ODO, 99 if k % 1200 else 100, "idle", True, docked=True)
        assert a is None and st["state"] == "ok", (k, st)
    # same, but the recording tail is down: the bridge passes no pose (odom is no evidence)
    dn = Failsafe(idle_min=60, dock_xy=(0.0, 0.0))
    for k in range(0, 20000, 600):
        assert dn.tick(k, None, 99, "idle", True, docked=None)[0] is None
    lb = Failsafe(idle_min=60)
    lb.tick(0, P, 15, "idle", True); assert lb.tick(301, P, 15, "idle", True)[0] == "dock"
    # profile / hotspot layer
    hs = {"hotspots": [{"id": "hsA", "quad": square(2, 1, 1.0), "default_avoid": True, "count": 3, "room": "R"},
                       {"id": "hsB", "quad": square(-1, 1, 1.0), "default_avoid": False, "count": 1}]}
    json.dump(hs, open(os.path.join(d, "vac_hotspots.json"), "w"))
    s.nogo_mark(True, s.push_snapshot()[1])
    assert not s.needs_push()
    assert s.refresh_hotspots() and not s.needs_push()            # home: away layer is not sent
    assert s.set_profile("away") and s.needs_push()
    zs, sig, _w, _m = s.push_snapshot(); assert len(zs) == 1 and zs[0]["hid"] == "hsA"
    s.nogo_mark(True, sig); assert not s.needs_push() and s.nogo["pushed_away"] == 1
    s.hotspot_avoid("hsB", True); assert s.needs_push() and len(s.push_snapshot()[0]) == 2
    s.nogo_mark(True, s.push_snapshot()[1])
    assert not s.set_profile("away") and not s.needs_push()      # same profile again: no push
    s.set_profile("home"); assert s.needs_push() and len(s.push_snapshot()[0]) == 0
    s.nogo_mark(True, s.push_snapshot()[1])
    # manual hotspots: merged on refresh, avoided when away by default, survive a regenerated
    # vac_hotspots.json (even one that already carries a stale manual copy), removable
    mh = s.manual_add(2.0, -3.0, 0.6, "threshold")
    assert any(h["id"] == mh and h["manual"] for h in s.nogo["hotspots"])
    a = [z for z in s.nogo["away_zones"] if z["hid"] == mh][0]
    assert a["on"] and abs(a["quad"][1][0] - a["quad"][0][0] - 1.2) < 1e-9
    hs["hotspots"].append({"id": mh, "manual": True, "quad": square(0, 0, 1), "x": 0, "y": 0})
    json.dump(hs, open(os.path.join(d, "vac_hotspots.json"), "w"))
    s.refresh_hotspots(force=True)
    assert [h["x"] for h in s.nogo["hotspots"] if h["id"] == mh] == [2.0]      # store wins, no dup
    s.set_profile("away"); assert len(s.push_snapshot()[0]) == 3
    s.hotspot_avoid(mh, False); assert len(s.push_snapshot()[0]) == 2
    q = clean_quad([[0, 0], [2, 0], [2, 1], [0, 1]])
    assert s.hotspot_quad("hsA", q) and not s.hotspot_quad("nope", q)
    s.refresh_hotspots(force=True)
    assert [z["quad"] for z in s.nogo["away_zones"] if z["hid"] == "hsA"] == [q]      # survives a rebuild
    m2 = s.manual_add(1, 0.5, 0.6, "box", True, q)
    assert [z["quad"] for z in s.nogo["away_zones"] if z["hid"] == m2] == [q]
    assert s.manual_remove(m2) and m2 not in s.nogo["hotspot_quad"]
    assert s.manual_remove(mh) and not any(h["id"] == mh for h in s.nogo["hotspots"])
    assert not s.manual_remove(mh)
    s.set_profile("home"); s.nogo_mark(True, s.push_snapshot()[1])
    # another process imports a fault; our next write must keep it
    o = Store(d, d, log=lambda m: None, mirror=False)
    time.sleep(0.01)
    assert o.import_faults([{"t": 5.0, "codes": ["E7004_MACHINE_STUCK"], "x": 1, "y": 1, "src": "ebag"}]) == 1
    os.utime(os.path.join(d, "faults.json"), None)
    s.record_fault(["EXCEPTION_X"], {"x": 3.0, "y": 3.0}, 50, "clean")
    assert any(f.get("src") == "ebag" for f in s.faults)
    s2 = Store(d, d, log=lambda m: None)   # persistence round-trip
    assert len(s2.faults) == 3 and s2.link["last_seen"] and s2.nogo["profile"] == "home"
    print("l60_store selftest OK")


if __name__ == "__main__":
    _selftest()
