#!/usr/bin/env python3
"""Persist the vacuum's native path on HA, independently of dashboard clients.

Fed by the existing BagTail reader: no extra robot connection or polling. Native
path resets delimit cleans; recording-file rotation, pause and reconnect do not.
The path and replay cursor commit together, so restarting mid-clean is idempotent.
"""
import argparse
import json
import os
import time

import l60_bag as B


class Trail:
    def __init__(self, output):
        self.output = output
        self.last_write = 0.0
        self.dirty = False
        try:
            with open(output) as f:
                self.data = json.load(f)
            if self.data.get("v") != 1 or not isinstance(self.data.get("path"), list):
                raise ValueError("invalid trail")
        except (OSError, ValueError, TypeError, AttributeError):
            self.data = {"v": 1, "frame": "vacuum_map.json metres", "robot_w": 0.33,
                         "session": None, "updated": None, "path": [], "cursor": {}}

    def record(self, filename, offset, kind, sb, name, stamp, payload):
        if not filename or stamp < 1e9:
            return
        # _temp -> final rename must retain identity. R number + start time also
        # distinguishes recordings if the device ever reuses a sequence number.
        file_id = filename.split("~")[0].removesuffix("_temp.ebag").removesuffix(".ebag")
        cursor = self.data["cursor"]
        if cursor.get("file") == file_id and offset <= cursor.get("offset", 0):
            return
        if cursor.get("file", "") > file_id:
            return                         # an older archive replay cannot roll back the trail
        relevant = kind == 4 and sb in (2, 8)
        status = kind == 5 and name.endswith(".app.Status")
        if not relevant and not status:
            return
        self.data["cursor"] = {"file": file_id, "offset": offset}
        if relevant:
            if not payload:
                self.data["path"] = []
                self.data["session"] = "%s:%s" % (file_id, offset)
            else:
                if self.data["session"] is None:
                    self.data["session"] = "%s:%s" % (file_id, offset)
                path = self.data["path"]
                for x, y, flags in B.path_points(payload):
                    pen_up = bool(flags & 0x10) or not path
                    path.append([round(stamp, 3), x, y, B.path_kind(flags), int(pen_up)])
        else:
            st = B.g1(B.sub(B.pb(payload), 1), 2, 0)
            self.data["state"] = B.STATE.get(st, "unknown")
        self.dirty = True

    def add_pose(self, stamp, x, y, reset=False, state=None):
        """Append a live map-frame pose (from everest-server cmd 80 / cmd 81) directly."""
        if reset:
            self.data["path"] = []
            self.data["session"] = "everest:%d" % int(stamp)
            self.dirty = True
            return
        if state is not None and self.data.get("state") != state:
            self.data["state"] = state
            self.dirty = True
        if x is None or y is None:
            return
        rx, ry = round(float(x), 3), round(float(y), 3)
        path = self.data["path"]
        if path:
            dx = rx - path[-1][1]
            dy = ry - path[-1][2]
            dist2 = dx * dx + dy * dy
            if dist2 < 0.0009:  # < 3 cm jitter while stationary
                return
            pen_up = 1 if dist2 > 0.36 else 0  # > 0.6 m teleport = lift pen
        else:
            if self.data["session"] is None:
                self.data["session"] = "everest:%d" % int(stamp)
            pen_up = 1
        path.append([round(float(stamp), 3), rx, ry, "clean", pen_up])
        if len(path) > 20000:
            del path[:-15000]
        self.dirty = True

    def set_state(self, state):
        if state and self.data.get("state") != state:
            self.data["state"] = state
            self.dirty = True

    def flush(self, force=False):
        now = time.monotonic()
        if not self.dirty or (not force and now - self.last_write < 2):
            return
        self.data["updated"] = round(time.time(), 3)
        # Atomic replacement: readers see either complete snapshot, never half JSON.
        out_dir = os.path.dirname(self.output)
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
        temp = self.output + ".tmp"
        with open(temp, "w") as f:
            json.dump(self.data, f, separators=(",", ":"), allow_nan=False)
        os.replace(temp, self.output)
        self.last_write = now
        self.dirty = False


def replay(trail, filename):
    """Backfill HA's existing archives without contacting or commanding the robot."""
    from l60_bagtail import RecordStream, _local_off
    stream = RecordStream(lambda k, s, n, t, p: trail.record(
        os.path.basename(filename), stream.record_end, k, s, n, t - _local_off(t), p))
    with open(filename, "rb") as f:
        while chunk := f.read(65536):
            stream.feed(chunk)
    trail.flush(force=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True)
    parser.add_argument("bags", nargs="+")
    args = parser.parse_args()
    trail = Trail(args.output)
    for filename in sorted(args.bags):
        replay(trail, filename)
    print("trail: %d points, session %s" % (len(trail.data["path"]), trail.data["session"]))
