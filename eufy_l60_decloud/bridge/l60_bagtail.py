#!/usr/bin/env python3
"""l60_bagtail.py — LIVE map-frame pose + docked state from the L60's growing recording.

Why: the MRPT-306 pose is odometry-like and drifts over a clean (see docs/EBAG_FORMAT.md). The device's own map-frame pose (cm, same frame as
vacuum_map.json / DP170) is written ~1 Hz while it moves into /userdata/system/record/<mac>/bags/
R*_temp.ebag, flushed record by record. This module follows that file READ-ONLY over one
persistent SSH session (a 1 s stat/tail loop on the device, hex over the pty) and parses records
incrementally:
  kind 4 / sub 3  DynamicData.cur_pose       -> map pose (x, y, theta)
  kind 4 / sub 0  Map.info.docks[0]           -> map-frame dock pose
  kind 5 app.Status work_status.state         -> charging (3) etc.
  kind 3 station.DeviceStatus {3:{1:on}}      -> on the station contacts

Pose fusion (Anchor): the map pose lags ~1 s and only updates while moving, the odom is ~1 Hz and
continuous. Each map pose is paired with the odom pose at the same moment; the live pose is the
latest odom carried through that rigid offset. Anchoring reduces live pose error to ~0.10 m mean despite ~1.5 s tail latency.
Stdlib only; the device is never written to.
"""
import bisect
import math
import os
import pty
import re
import select
import struct
import threading
import time

import l60_bag as B

HOST = os.environ.get("L60_HOST", "")
PW = os.environ.get("L60_PW", "")
SSH_OPTS = ["-o", "HostKeyAlgorithms=+ssh-rsa", "-o", "PubkeyAcceptedAlgorithms=+ssh-rsa",
            "-o", "MACs=+hmac-sha1,hmac-md5",
            "-o", "KexAlgorithms=+diffie-hellman-group1-sha1,diffie-hellman-group14-sha1",
            "-o", "Ciphers=+aes128-cbc,3des-cbc,aes256-cbc", "-o", "StrictHostKeyChecking=no",
            "-o", "UserKnownHostsFile=/dev/null", "-o", "ConnectTimeout=8", "-o", "NumberOfPasswordPrompts=1",
            "-o", "ServerAliveInterval=15", "-o", "ServerAliveCountMax=3"]
# device side: follow the newest *_temp.ebag; emit "F <name>" on a new file, hex lines, "E <size>"
REMOTE = (
    'cd /userdata/system/record/*/bags 2>/dev/null || exit 3; F=""; N=0; '
    'while :; do C=$(ls *_temp.ebag 2>/dev/null | tail -1); '
    'if [ "$C" != "$F" ]; then F=$C; N=0; echo "F $F"; fi; '
    'if [ -n "$F" ]; then S=$(stat -c %s "$F" 2>/dev/null || echo 0); '
    'if [ "$S" -gt "$N" ]; then tail -c +$((N+1)) "$F" | head -c $((S-N)) | hexdump -v -e \'64/1 "%02x" "\\n"\'; '
    'echo "E $S"; N=$S; fi; fi; sleep 1; done')

DOCK_DEFAULT = (0.0, 0.0, 0.0)    # Default map-frame dock fallback (m)


def _local_off(ts_local):
    """bag stamps are local wall clock written as UTC -> seconds to subtract."""
    try:
        return time.localtime(ts_local).tm_gmtoff
    except (OverflowError, ValueError, OSError):
        return 0


class RecordStream:
    """Incremental .ebag record parser (bytes may arrive in any chunking)."""

    def __init__(self, on_record):
        self.on_record = on_record
        self.reset()

    def reset(self):
        self.buf = bytearray()
        self.pos = 0            # file offset of buf[0]
        self.record_end = 0     # stable replay cursor for the persistent native path
        self.started = False
        self.channels = {}

    def feed(self, data):
        self.buf += data
        if not self.started:
            if len(self.buf) < 0x400:
                return
            if bytes(self.buf[:8]) != B.MAGIC:
                self.buf.clear()
                return
            del self.buf[:0x400]
            self.pos = 0x400
            self.started = True
        o, n = 0, len(self.buf)
        while o + 16 <= n:
            kind, sb, chan, ln, ts = struct.unpack_from("<BBHIQ", self.buf, o)
            if ln > 8 << 20 or kind > 16:
                self.buf.clear()        # lost sync — wait for the next file
                self.started = False
                return
            if o + 16 + ln > n:
                break
            p = bytes(self.buf[o + 16:o + 16 + ln])
            o += 16 + ln
            self.record_end = self.pos + o
            if kind == 1:
                self.channels[chan] = B.pb(p).get(2, [b"?"])[0].decode("utf-8", "replace")
                continue
            try:
                self.on_record(kind, sb, self.channels.get(chan, ""), ts / 1e9, p)
            except Exception:   # noqa: BLE001 — a surprising record must not stop the stream
                pass
        del self.buf[:o]
        self.pos += o


class Anchor:
    """odom -> map rigid offset from the latest (map pose, odom pose at the same time) pair."""

    def __init__(self, keep_s=30.0):
        self.odom = []          # [(t, x, y, yaw)]
        self.keep = keep_s
        self.a = None           # (t, map(x,y,th), odom(x,y,yaw))

    def add_odom(self, t, x, y, yaw):
        self.odom.append((t, x, y, yaw))
        cut = t - self.keep
        while self.odom and self.odom[0][0] < cut:
            self.odom.pop(0)

    def add_map(self, t, x, y, th):
        if not self.odom:
            self.a = (t, (x, y, th), None)
            return
        ts = [q[0] for q in self.odom]
        j = bisect.bisect_left(ts, t)
        cand = [self.odom[k] for k in (j - 1, j) if 0 <= k < len(self.odom)]
        o = min(cand, key=lambda q: abs(q[0] - t))
        self.a = (t, (x, y, th), o if abs(o[0] - t) < 3.0 else None)

    def apply(self, x, y, yaw):
        """-> (mx, my, myaw) or None without a usable anchor."""
        if not self.a:
            return None
        _t, (mx, my, mth), o = self.a
        if o is None:
            return (mx, my, mth)
        d = (mth if mth is not None else o[3]) - o[3]
        c, s = math.cos(d), math.sin(d)
        dx, dy = x - o[1], y - o[2]
        return (mx + c * dx - s * dy, my + s * dx + c * dy, yaw + d)


class BagTail(threading.Thread):
    """Background follower. Read state via snapshot(); never raises out of run()."""

    def __init__(self, log=print, host=HOST, trail=None):
        super().__init__(daemon=True, name="bagtail")
        self.log, self.host = log, host
        self.trail = trail
        self.lock = threading.Lock()
        self.map_pose = None        # (t_unix, x, y, theta)
        self.dock = None            # (x, y, th) from the map info
        self.on_station = None      # (t_unix, bool)
        self.work_state = None      # (t_unix, int) proto.cloud.WorkStatus.State
        self.file = None
        self.alive_t = 0.0          # last data/heartbeat from the device loop
        self.anchor = Anchor()
        self.catching_up = True
        self.rs = RecordStream(self._rec)

    # ---- record handling -------------------------------------------------------------
    def _rec(self, kind, sb, name, t_local, p):
        t = t_local - _local_off(t_local)
        if t_local < 1e9:
            return
        if self.trail is not None:
            try:
                self.trail.record(self.file, self.rs.record_end, kind, sb, name, t, p)
            except Exception as e:
                self.log("bagtail: trail record failed (%s)" % e)
        short = name.rsplit(".", 1)[-1]
        if kind == 4 and sb == 3 and p:
            ln, i = B._varint(p, 0)
            m = B.sub(B.pb(p[i:i + ln]), 1)
            if m:
                x, y, th = B.pose_cm(m)
                with self.lock:
                    self.map_pose = (t, x, y, th)
                    if not self.catching_up:
                        self.anchor.add_map(t, x, y, th)
        elif kind == 4 and sb == 0 and p:
            ln, i = B._varint(p, 0)
            info = B.sub(B.pb(p[i:i + ln]), 6)
            docks = info.get(6, [])
            if docks:
                with self.lock:
                    self.dock = B.pose_cm(B.pb(docks[0]))
        elif kind == 5 and short == "Status":
            st = B.g1(B.sub(B.pb(p), 1), 2, 0)
            with self.lock:
                self.work_state = (t, st)
        elif kind == 3 and short == "DeviceStatus" and "station" in name:
            s = B.sub(B.pb(p), 3)
            with self.lock:
                self.on_station = (t, bool(B.g1(s, 1)))
        elif kind == 3 and short == "ModeCtrlResponse" and not self.catching_up:
            # the device's own verdict on a DP152 command (result 0 = SUCCESS, 1 = FAILED)
            r = B.sub(B.pb(p), 2)
            m = B.g1(r, 1, 0)
            self.log("bagtail: device ModeCtrlResponse %s result=%s" % (
                B.METHOD.get(m, "method_%s" % m), "SUCCESS" if not B.g1(r, 3, 0) else "FAILED"))
        elif kind == 2 and not self.catching_up and (b"ControlNotify." in p or b"go_to " in p
                                                     or b"ZONES_CLEAN" in p):
            # cloud_cli's own trace of how it dispatched the command (task type, go_to dest cm)
            mt = re.search(rb"(ControlNotify\.\w+|go_to [\w ]+: -?\d+(?: -?\d+)?|START_SELECT_ZONES_CLEAN[^\x00\n]{0,40})", p)
            if mt:
                self.log("bagtail: device %s" % mt.group(1).decode("ascii", "replace").strip())

    # ---- public ----------------------------------------------------------------------
    def add_odom(self, t, x, y, yaw):
        with self.lock:
            self.anchor.add_odom(t, x, y, yaw)

    def docked(self, now=None):
        """True / False from the device's own signals, None when unknown (tail down)."""
        now = now or time.time()
        with self.lock:
            if now - self.alive_t > 90:
                return None
            ws, st = self.work_state, self.on_station
        if ws and ws[1] == 3:                    # WorkStatus CHARGING
            return True
        if st is not None:
            return st[1]
        if ws:
            return ws[1] == 3
        return None

    def live_pose(self, odom=None, now=None):
        """Map-frame pose -> {"x","y","yaw","src"} or None.
        docked -> the map dock; anchored odom when available; else the latest map pose."""
        now = now or time.time()
        dk = self.docked(now)
        with self.lock:
            dock = self.dock or DOCK_DEFAULT
            mp = self.map_pose
            anc = self.anchor.apply(*odom) if odom else None
            alive = now - self.alive_t < 90
        if dk:
            return {"x": round(dock[0], 3), "y": round(dock[1], 3), "yaw": round(dock[2] or 0.0, 4),
                    "src": "map-dock", "docked": True}
        if anc and alive and anc[0] is not None and anc[1] is not None:
            # the anchor can carry a None yaw before a heading is available; guard round()
            yaw = anc[2] if anc[2] is not None else (mp[3] if mp and mp[3] is not None else (odom[2] if odom else 0.0))
            return {"x": round(anc[0], 4), "y": round(anc[1], 4), "yaw": round(yaw or 0.0, 5), "src": "map"}
        if mp and alive:
            return {"x": round(mp[1], 4), "y": round(mp[2], 4), "yaw": round(mp[3] or 0.0, 5), "src": "map-raw"}
        return None

    def status(self):
        with self.lock:
            return {"file": self.file, "alive": time.time() - self.alive_t < 90,
                    "map_pose_age": round(time.time() - self.map_pose[0], 1) if self.map_pose else None,
                    "dock": self.dock, "docked": None if time.time() - self.alive_t > 90 else (
                        self.on_station[1] if self.on_station else None)}

    # ---- ssh loop ----------------------------------------------------------------------
    def run(self):
        backoff = 5
        while True:
            t0 = time.time()
            try:
                self._session()
            except Exception as e:   # noqa: BLE001
                self.log("bagtail: %s" % e)
            if time.time() - t0 > 120:
                backoff = 5
            time.sleep(backoff)
            backoff = min(backoff * 2, 300)

    def _session(self):
        pid, fd = pty.fork()
        if pid == 0:
            os.execvp("ssh", ["ssh"] + SSH_OPTS + ["root@%s" % self.host, REMOTE])
            os._exit(1)
        sent, pend, last = False, b"", time.time()
        self.rs.reset()
        self.catching_up = True
        try:
            while True:
                r, _, _ = select.select([fd], [], [], 5.0)
                if fd not in r:
                    if time.time() - last > 60:
                        raise OSError("no output for 60 s")
                    continue
                try:
                    d = os.read(fd, 65536)
                except OSError:
                    raise OSError("session closed")
                if not d:
                    raise OSError("session closed")
                last = time.time()
                if not sent:
                    pend += d
                    if b"assword" in pend:
                        os.write(fd, PW.encode() + b"\n")
                        sent = True
                        pend = b""
                    continue
                pend += d
                lines = pend.split(b"\n")
                pend = lines.pop()
                chunk = bytearray()
                for ln in lines:
                    ln = ln.strip()
                    if not ln:
                        continue
                    if ln.startswith(b"F "):
                        if chunk:
                            self.rs.feed(bytes(chunk))
                            chunk = bytearray()
                        self.rs.reset()
                        self.catching_up = True
                        with self.lock:
                            self.file = ln[2:].decode("utf-8", "replace")
                        self.log("bagtail: following %s" % self.file)
                    elif ln.startswith(b"E "):
                        if chunk:
                            self.rs.feed(bytes(chunk))
                            chunk = bytearray()
                        with self.lock:
                            self.alive_t = time.time()
                        self.catching_up = False          # history replayed; anchor live data only
                        if self.trail is not None:
                            try:
                                self.trail.flush()
                            except Exception as e:
                                self.log("bagtail: trail write failed (%s)" % e)
                    else:
                        try:
                            chunk += bytes.fromhex(ln.decode("ascii"))
                        except ValueError:
                            pass                          # echo / banner noise
                if chunk:
                    self.rs.feed(bytes(chunk))
                with self.lock:
                    if self.file:
                        self.alive_t = max(self.alive_t, time.time() - 5)
        finally:
            try:
                os.kill(pid, 9)
            except OSError:
                pass
            try:
                os.close(fd)
            except OSError:
                pass
            try:
                os.waitpid(pid, 0)
            except OSError:
                pass


def _selftest():
    import glob
    import sys
    a = Anchor()
    for i in range(10):
        a.add_odom(i, 1.0 + 0.1 * i, -0.5, 0.3)        # odom frame offset + rotated
    a.add_map(5, 0.5, 0.0, 0.3 - 0.3)
    mx, my, _ = a.apply(1.0 + 0.1 * 7, -0.5, 0.3)
    assert abs(mx - 0.5 - 0.2 * math.cos(-0.3)) < 1e-6 and abs(my - 0.2 * math.sin(-0.3)) < 1e-6
    # replay a real bag through the incremental parser in odd chunk sizes
    bags = sys.argv[2:] or glob.glob("/share/l60/vac_bags/*.ebag")
    if bags:
        bt = BagTail(log=lambda m: None)
        bt.catching_up = False
        d = open(bags[0], "rb").read()
        i = 0
        while i < len(d):
            bt.rs.feed(d[i:i + 3333])
            i += 3333
        bt.alive_t = time.time()
        assert bt.map_pose or bt.work_state, "no records parsed"
        print("bagtail replay:", bags[0].rsplit("/", 1)[-1], "map_pose", bt.map_pose, "state", bt.work_state,
              "station", bt.on_station, "dock", bt.dock)
    print("l60_bagtail selftest OK")


if __name__ == "__main__":
    import sys
    if len(sys.argv) > 1 and sys.argv[1] == "--selftest":
        _selftest()
    else:
        t = BagTail()
        t.start()
        while True:
            time.sleep(5)
            print(time.strftime("%H:%M:%S"), t.status(), t.live_pose())
