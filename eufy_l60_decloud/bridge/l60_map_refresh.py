#!/usr/bin/env python3
"""l60_map_refresh.py — render /config/www/l60/vacuum_map.{png,json} from the L60's own
files (pulled read-only over SCP, never the :6000 stream the bridge owns):
  /userdata/log/scheme_data.info1           occupancy grid + the robot's ROOM OUTLINES and doors
  /userdata/log/customer_map_list_path.plan current room ids/names/centres
JSON: rooms[] (id = DP152/DP170 id, name, type, polygon, label_m, color_idx), doors[], walls[].
Pure stdlib. Runs once and exits. Offline: --scheme F --plan F --out-dir D.
After a live room edit the bridge runs it with --wait-change/--edit-ref (see l60_bridge map_edit).
"""
import json, math, os, re, struct, socket, subprocess, sys, time
from collections import deque

L60_DIR = os.environ.get("L60_DIR", os.path.dirname(os.path.abspath(__file__)))
_ENV_CFG = {}
_ENV_PATH = os.path.join(L60_DIR, "config.env")
if os.path.exists(_ENV_PATH):
    for _ln in open(_ENV_PATH, encoding="utf-8"):
        _ln = _ln.strip()
        if _ln and not _ln.startswith("#") and "=" in _ln:
            _k, _v = _ln.split("=", 1)
            _ENV_CFG[_k.strip()] = _v.strip()

HOST = os.environ.get("L60_HOST") or _ENV_CFG.get("L60_HOST", "")
WWW_DIR = os.environ.get("WWW_DIR") or _ENV_CFG.get("WWW_DIR", "/config/www/l60")
OUT_PNG = os.path.join(WWW_DIR, "vacuum_map.png")
OUT_JSON = os.path.join(WWW_DIR, "vacuum_map.json")
SCALE = 3
PLAN_PATH = "/userdata/log/customer_map_list_path.plan"


def grab(host, timeout=30):
    s = socket.create_connection((host, 6000), timeout=10)
    s.settimeout(timeout)
    buf = b""
    need = None
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            c = s.recv(65536)
            if not c:
                break
            buf += c
        except socket.timeout:
            break
        if need is None:
            off = buf.find(b"MRPTMessage")
            if off >= 0 and len(buf) >= off + 19:
                plen = struct.unpack_from("<I", buf, off + 15)[0]
                if 1000 < plen < 2000000 and b"COccupancyGridMap2D" in buf[off:off+40]:
                    need = off + 19 + plen
        if need and len(buf) >= need and b"COccupancyGridMap2D" in buf:
            break
    s.close()
    return buf

def parse_grid(buf):
    off = buf.find(b"COccupancyGridMap2D")
    if off < 0:
        raise RuntimeError("no map frame in stream")
    p = off + len(b"COccupancyGridMap2D") + 1  # + serialization version byte
    bits = buf[p]; p += 1
    size_x, size_y = struct.unpack_from("<II", buf, p); p += 8
    x_min, x_max, y_min, y_max, res = struct.unpack_from("<5f", buf, p); p += 20
    n = size_x * size_y
    cells = buf[p:p + n]
    if len(cells) < n:
        raise RuntimeError(f"map frame truncated ({len(cells)}/{n})")
    return size_x, size_y, x_min, x_max, y_min, y_max, res, cells

def shade(c):
    if c == 0:
        return 255        # unknown -> white
    if c >= 110:
        return 150        # occupied -> mid grey
    return 35             # free -> dark


# Room IDs at the UI/DP layer are 1..N (device internal plan IDs are 10..N+9; DP id = plan id - 9).
# Populated dynamically from the device's scheme_data.info1 / customer_map_list_path.plan.
MAP_ID = 1
ROOMS = []
TINTS = [(0xF4, 0xC7, 0xC3), (0xBB, 0xDE, 0xFB), (0xC8, 0xE6, 0xC9),
         (0xFF, 0xEC, 0xB3), (0xE1, 0xBE, 0xE7), (0xB2, 0xDF, 0xDB)]

def shade_rgb(c, tint):
    if c == 0:
        return (255, 255, 255)
    if c >= 110:
        return (120, 120, 120)
    return tint

def write_png(path, w, h, rows):
    """Minimal 8-bit grayscale PNG writer (no PIL needed)."""
    import zlib
    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    raw = b"".join(b"\x00" + bytes(r) for r in rows)  # filter type 0 per scanline
    png = (b"\x89PNG\r\n\x1a\n"
           + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(raw, 6))
           + chunk(b"IEND", b""))
    with open(path, "wb") as f:
        f.write(png)

def upscale_aa(grid, w, h, scale):
    """Anti-aliased upscale of the cell colour grid: bilinear sampling at each output
    pixel's centre, so wall/room edges blend smoothly over one cell instead of the hard
    nearest-neighbour stair-steps (which read as jagged walls on the dashboard)."""
    # per-output-column cell-space sample position -> (c0, c1, tx) as integer weights 0..256
    cols = []
    for ox in range(w * scale):
        fx = (ox + 0.5) / scale - 0.5
        fx = min(max(fx, 0.0), w - 1.0)
        c0 = int(fx)
        c1 = min(c0 + 1, w - 1)
        tx = int((fx - c0) * 256 + 0.5)
        cols.append((c0 * 3, c1 * 3, tx, 256 - tx))
    rows = []
    for oy in range(h * scale):
        fy = (oy + 0.5) / scale - 0.5
        fy = min(max(fy, 0.0), h - 1.0)
        r0 = int(fy)
        r1 = min(r0 + 1, h - 1)
        ty = int((fy - r0) * 256 + 0.5)
        tyi = 256 - ty
        rowA, rowB = grid[r0], grid[r1]
        out = bytearray(w * scale * 3)
        o = 0
        for a0, a1, tx, txi in cols:
            for ch in range(3):
                top = rowA[a0 + ch] * txi + rowA[a1 + ch] * tx
                bot = rowB[a0 + ch] * txi + rowB[a1 + ch] * tx
                out[o + ch] = (top * tyi + bot * ty + 32768) >> 16
            o += 3
        rows.append(bytes(out))
    return rows

# ---------------------------------------------------------------------------
# VECTORISATION — raster occupancy -> clean wall polylines + room polygons.
#
# The 5 cm raster, upscaled, reads as stair-stepped and jagged; derive clean straight wall
# polylines directly from the occupancy grid:
#
#   1. Trace the boundary of the FREE space (not of the wall blobs). The free/non-free frontier is
#      the wall LINE — one stroke per wall, which is what the OEM app draws. Walls traced as blobs
#      would give a double line, one per face.
#      Each free cell contributes its edges that face a non-free neighbour, emitted with the
#      interior on the left; chaining them by endpoint yields closed rectilinear loops
#      (counter-clockwise outer, clockwise holes).
#   2. Simplify with Ramer–Douglas–Peucker: collinear cell steps collapse, and a 45° staircase
#      becomes one diagonal.
#   3. Regularise: histogram the segment directions to find the floor plan's dominant axis, snap every
#      near-axis edge onto that axis (or its perpendicular), then rebuild each vertex as the
#      INTERSECTION of its two snapped edges — so snapping cannot tear the polygon open.
#
# Pure stdlib, runs in under a second.
# ---------------------------------------------------------------------------

# 0 = never observed, 1..109 = free (log-odds, ~77 typical), 127 = device-infilled free floor,
# 129 and >=130 = occupied.
FREE = lambda c: (0 < c < 110) or c == 127   # noqa: E731
RDP_CELLS = 1.2                       # simplify tolerance, in cells
SNAP_DEG = 12.0                       # snap edges within this of the dominant axis
MIN_LOOP_M2 = 0.09                    # drop loops smaller than this (raster speckle)
MIN_SEED_CELLS = 25                   # a room-centre seed must reach >=this many connected free
                                       # cells so a centroid near a wall crack cannot seed a room
                                       # inside an isolated raster gap (see local_free_count()).


def trace_loops(mask, w, h):
    """Boundary loops of a boolean cell mask, in CORNER-lattice integer coords."""
    edges = {}
    def add(a, b):
        edges.setdefault(a, []).append(b)
    at = lambda x, y: (0 <= x < w and 0 <= y < h and mask[y * w + x])
    for y in range(h):
        row = y * w
        for x in range(w):
            if not mask[row + x]:
                continue
            if not at(x, y - 1): add((x, y), (x + 1, y))                  # bottom, +x
            if not at(x + 1, y): add((x + 1, y), (x + 1, y + 1))          # right,  +y
            if not at(x, y + 1): add((x + 1, y + 1), (x, y + 1))          # top,    -x
            if not at(x - 1, y): add((x, y + 1), (x, y))                  # left,   -y
    loops = []
    while edges:
        start = next(iter(edges))
        loop = [start]
        cur = start
        while True:
            nxts = edges.get(cur)
            if not nxts:
                break
            nxt = nxts.pop()
            if not nxts:
                del edges[cur]
            if nxt == start:
                break
            loop.append(nxt)
            cur = nxt
        if len(loop) >= 4:
            loops.append(loop)
    return loops


def rdp(pts, eps):
    n = len(pts)
    if n < 3:
        return list(pts)
    keep = [False] * n
    keep[0] = keep[-1] = True
    stack = [(0, n - 1)]
    while stack:
        a, b = stack.pop()
        if b - a < 2:
            continue
        ax, ay = pts[a]
        dx, dy = pts[b][0] - ax, pts[b][1] - ay
        ln = math.hypot(dx, dy)
        best, bd = -1, eps
        if ln < 1e-9:
            for i in range(a + 1, b):
                d = math.hypot(pts[i][0] - ax, pts[i][1] - ay)
                if d > bd:
                    best, bd = i, d
        else:
            dx, dy = dx / ln, dy / ln
            for i in range(a + 1, b):
                d = abs((pts[i][0] - ax) * dy - (pts[i][1] - ay) * dx)
                if d > bd:
                    best, bd = i, d
        if best >= 0:
            keep[best] = True
            stack.append((a, best))
            stack.append((best, b))
    return [p for p, k in zip(pts, keep) if k]


def dominant_angle(polys):
    """Length-weighted modal edge direction, folded into [0, 90).

    Two passes: pick the modal 1° bin, then take the length-weighted mean of the edges inside that
    bin ±1. The refinement matters — reporting the bin CENTRE would skew a perfectly axis-aligned
    flat by half a degree, and every wall would then be snapped onto that skew.
    """
    edges = []
    for p in polys:
        for i in range(len(p)):
            ax, ay = p[i]
            bx, by = p[(i + 1) % len(p)]
            L = math.hypot(bx - ax, by - ay)
            if L < 1e-6:
                continue
            edges.append((math.degrees(math.atan2(by - ay, bx - ax)) % 90.0, L))
    if not edges:
        return 0.0
    bins = [0.0] * 90
    for a, L in edges:
        bins[int(a) % 90] += L
    k = max(range(90), key=lambda i: bins[i])
    num = den = 0.0
    for a, L in edges:
        d = ((a - k - 0.5 + 45.0) % 90.0) - 45.0      # signed distance to the bin, wrapped
        if abs(d) <= 1.5:
            num += (k + 0.5 + d) * L
            den += L
    return (num / den) % 90.0 if den else float(k) + 0.5


def regularise(poly, base_deg, snap_deg=None):
    """Snap near-axis edges to the dominant axis grid, then re-derive vertices as intersections."""
    n = len(poly)
    if n < 4:
        return poly
    lines = []                                   # (nx, ny, c) with nx*x + ny*y = c
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        ang = math.degrees(math.atan2(by - ay, bx - ax))
        # nearest allowed direction = base_deg + k*90
        k = round((ang - base_deg) / 90.0)
        target = base_deg + 90.0 * k
        if abs(((ang - target + 180) % 360) - 180) > (snap_deg or SNAP_DEG):
            target = ang                          # too far off-axis (a real diagonal) — leave it
        t = math.radians(target)
        dx, dy = math.cos(t), math.sin(t)
        nx, ny = -dy, dx                          # edge normal
        mx, my = (ax + bx) / 2.0, (ay + by) / 2.0  # snap about the edge midpoint
        lines.append((nx, ny, nx * mx + ny * my))
    out = []
    for i in range(n):
        n1 = lines[i - 1]
        n2 = lines[i]
        det = n1[0] * n2[1] - n1[1] * n2[0]
        if abs(det) < 1e-6:                       # (near-)parallel neighbours: keep the vertex
            out.append(poly[i])
        else:
            x = (n1[2] * n2[1] - n1[1] * n2[2]) / det
            y = (n1[0] * n2[2] - n1[2] * n2[0]) / det
            # a runaway intersection means the snap was wrong for this corner — fall back
            out.append((x, y) if math.hypot(x - poly[i][0], y - poly[i][1]) < 0.6 else poly[i])
    return out


def merge_collinear(poly, tol_deg=2.5, min_edge=0.02):
    """Drop vertices between edges that now point the same way (or that bound a sliver).

    Snapping straightens a staircase into several parallel segments; without this pass they stay as
    separate edges with tiny jogs between them, and an off-axis wall keeps a ragged outline.
    """
    p = list(poly)
    changed = True
    while changed and len(p) > 3:
        changed = False
        n = len(p)
        for i in range(n):
            a, b, c = p[(i - 1) % n], p[i], p[(i + 1) % n]
            a1 = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
            a2 = math.degrees(math.atan2(c[1] - b[1], c[0] - b[0]))
            d = abs(((a1 - a2 + 180) % 360) - 180)
            short = math.hypot(b[0] - a[0], b[1] - a[1]) < min_edge
            spike = d >= 180.0 - tol_deg                 # there-and-back: a zero-width sliver
            if d <= tol_deg or short or spike:
                del p[i]
                changed = True
                break
    return p


def orthogonalise(poly, base_deg, max_len):
    """Replace short leftover diagonals (furniture nibbling the outline) by an axis-aligned step,
    choosing the corner OUTSIDE the chord so the room keeps its full floor. Long diagonals stay
    (a real angled wall). Works in the floor plan's own axis frame (base_deg)."""
    if len(poly) < 4:
        return poly
    t = math.radians(base_deg)
    c, s_ = math.cos(t), math.sin(t)
    fwd = lambda p: (p[0] * c + p[1] * s_, -p[0] * s_ + p[1] * c)      # noqa: E731
    back = lambda p: (p[0] * c - p[1] * s_, p[0] * s_ + p[1] * c)      # noqa: E731
    q = [fwd(p) for p in poly]
    ccw = shoelace(q) > 0
    out = []
    n = len(q)
    for i in range(n):
        a, b = q[i], q[(i + 1) % n]
        out.append(a)
        dx, dy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(dx, dy)
        if L < 1e-9 or L > max_len or abs(dx) < 1e-6 or abs(dy) < 1e-6:
            continue
        for corner in ((b[0], a[1]), (a[0], b[1])):
            # the corner lies right of a->b (outside for a CCW ring) or left (outside for CW)
            cross = dx * (corner[1] - a[1]) - dy * (corner[0] - a[0])
            if (cross < 0) == ccw:
                out.append(corner)
                break
    return [back(p) for p in out]


def shoelace(p):
    a = 0.0
    for i in range(len(p)):
        x1, y1 = p[i]
        x2, y2 = p[(i + 1) % len(p)]
        a += x1 * y2 - x2 * y1
    return a / 2.0


def vectorise(mask, w, h, to_m, res, base_deg=None, rdp_cells=None, snap_deg=None, min_edge=0.02, ortho_m=0.0):
    """mask -> list of simplified, regularised polygons in METRES."""
    loops = trace_loops(mask, w, h)
    polys = []
    for lp in loops:
        m = [to_m(x, y) for (x, y) in lp]
        s = rdp(m, (rdp_cells or RDP_CELLS) * res)
        if len(s) >= 3 and abs(shoelace(s)) >= MIN_LOOP_M2:
            polys.append(s)
    if not polys:
        return [], 0.0
    base = dominant_angle(polys) if base_deg is None else base_deg
    out = []
    for p in polys:
        q = merge_collinear(regularise(p, base, snap_deg), min_edge=min_edge)
        if ortho_m:
            q = merge_collinear(orthogonalise(q, base, ortho_m), min_edge=min_edge)
            q = merge_collinear(regularise(q, base, snap_deg), min_edge=min_edge)
        if len(q) >= 3 and abs(shoelace(q)) >= MIN_LOOP_M2:
            out.append([[round(x, 4), round(y, 4)] for (x, y) in q])
    return out, base


# ---------------------------------------------------------------------------
# DEVICE ROOMS — the rooms the robot actually uses, parsed from scheme_data.info1.
#
# /userdata/log/scheme_data.info1 is an MRPT-serialised CSchemeData: the COccupancyGridMap2D
# (parse_grid above) FOLLOWED BY one `CAreaGeneration` object per room — the robot's own room
# segmentation, rewritten by the device on MAP_SAVE (DP172) after a merge/divide.
# Layout per area (little-endian, parsed from device scheme_data.info1):
#   0x8f "CAreaGeneration" <ver u8=5> <index u32> <room id u32: 10..>        (DP id = room id - 9)
#   CRobotPose2D centre                                  (== the .plan centre for that id)
#   u32 N + N x CRobotPose2D  = the room OUTLINE, an ordered 8-connected ring of boundary-cell
#                               centres in map metres (same frame/grid as the occupancy map)
#   ... more pose lists, CCandidateDoor objects (each: two CRobotPose2D = the door jambs) ...
#   u32 N + N x (u16 cx, u16 cy, u8) = the same outline in grid cells
#   u32 len + name + 0x01 + u32 colour index (the app's 4-colour room colouring)
# CRobotPose2D = 0x8c"CRobotPose2D" 00 0x87"CPose2D" 01 <x f64><y f64><phi f64> 88 88 (49 bytes).
#
# Rendering from the device's own room outlines avoids flood-fill leakage across wall gaps
# and tracks room renumbering cleanly after merge/divide edits.
# ---------------------------------------------------------------------------

# Room outline smoothing tuned to preserve alcoves, recesses, and doorway openings.
ROOM_RDP_CELLS = 1.5
ROOM_SNAP_DEG = 12.0
ROOM_MIN_EDGE_M = 0.05
ROOM_ORTHO_M = 0.35         # only diagonals shorter than this become an axis-aligned step
# The device outline is its cleanable area — it stops short of walls, recesses, niches,
# and doorway throats. Grow each room back out into the adjacent observed floor (never
# through a wall, never into another room) so those real features — and door openings — show.
ROOM_GROW_CELLS = 14        # 0.7 m at 5 cm

POSE_TAG = b"\x8cCRobotPose2D\x00\x87CPose2D\x01"
POSE_LEN = 49


def _pose_runs(d, a, b):
    """Contiguous runs of CRobotPose2D objects in d[a:b] -> [[offset, [(x, y), ...]], ...]."""
    runs, cur = [], None
    p = d.find(POSE_TAG, a)
    while 0 <= p < b:
        x, y, _phi = struct.unpack_from("<3d", d, p + len(POSE_TAG))
        if cur is not None and p == cur[0] + POSE_LEN * len(cur[1]):
            cur[1].append((x, y))
        else:
            cur = [p, [(x, y)]]
            runs.append(cur)
        p = d.find(POSE_TAG, p + 1)
    return runs


def parse_areas(d):
    """CAreaGeneration rooms from a scheme_data.info1 buffer. Never raises; [] when absent."""
    out = []
    try:
        starts = [m.start() for m in re.finditer(rb"\x8fCAreaGeneration", d)]
        for k, s in enumerate(starts):
            e = starts[k + 1] if k + 1 < len(starts) else len(d)
            idx, rid = struct.unpack_from("<II", d, s + 17)
            runs = _pose_runs(d, s, e)
            if len(runs) < 2 or not (0 < rid < 1000):
                continue
            outline = runs[1][1]
            # the outline is length-prefixed; a mismatch means the layout moved -> skip the area
            if struct.unpack_from("<I", d, runs[1][0] - 4)[0] != len(outline) or len(outline) < 8:
                continue
            name, colour = None, None
            for m in re.finditer(rb"([\x01-\x40])\x00\x00\x00([ -~\x80-\xff]{1,64}?)\x01([\x00-\x0f])\x00\x00\x00", d[s:e]):
                if len(m.group(2)) == m.group(1)[0]:
                    name = m.group(2).decode("utf-8", "replace")
                    colour = m.group(3)[0]
                    break
            doors = []
            for m in re.finditer(rb"\x8eCCandidateDoor", d[s:e]):
                dp = s + m.start()
                r = _pose_runs(d, dp, min(e, dp + 260))
                if r and len(r[0][1]) >= 2:
                    doors.append(r[0][1][:2])
            out.append({"id": rid, "index": idx, "centre": runs[0][1][0], "outline": outline,
                        "name": name, "colour": colour, "doors": doors})
    except Exception as e:  # noqa: BLE001 — a format surprise must fall back, never crash
        print("scheme areas: parse failed (%s) — falling back" % e, flush=True)
        return []
    return out


def parse_plan(data):
    """customer_map_list_path.plan -> {plan_id: (name, (cx, cy))} for the CURRENT room table.
    Record: 0x8a"CCleanRoom" 01 <id u16> e4 07 <8 x 00> <name len u8> <name> <2 bytes> <cx f32><cy f32>.
    The file repeats the table (CRoomCleanPlan copies); the first occurrence of an id wins."""
    rooms = {}
    for m in re.finditer(rb"CCleanRoom", data):
        p = m.start()
        try:
            pid = struct.unpack_from("<H", data, p + 11)[0]
            nlen = data[p + 23]
            name = data[p + 24:p + 24 + nlen].decode("utf-8", "replace")
            cx, cy = struct.unpack_from("<ff", data, p + 24 + nlen + 2)
        except (struct.error, IndexError):
            continue
        if pid in rooms or not (0 < pid < 1000) or not (-50 < cx < 50 and -50 < cy < 50):
            continue
        rooms[pid] = (name, (round(cx, 4), round(cy, 4)))
    return rooms


# ---- small raster helpers (pure python; the HA box has no numpy) ----------------------------
def fill_ring(ring_cells, w, h):
    """Even-odd scanline fill of a closed ring given in (float) cell coords + the ring cells."""
    m = bytearray(w * h)
    n = len(ring_cells)
    ys = [p[1] for p in ring_cells]
    y0, y1 = max(0, int(min(ys))), min(h - 1, int(max(ys)) + 1)
    for cy in range(y0, y1 + 1):
        yc = cy + 0.5
        xs = []
        for i in range(n):
            ax, ay = ring_cells[i]
            bx, by = ring_cells[(i + 1) % n]
            if (ay > yc) != (by > yc):
                xs.append(ax + (yc - ay) * (bx - ax) / (by - ay))
        xs.sort()
        for j in range(0, len(xs) - 1, 2):
            a, b = int(math.ceil(xs[j] - 0.5)), int(math.floor(xs[j + 1] - 0.5))
            for cx in range(max(0, a), min(w - 1, b) + 1):
                m[cy * w + cx] = 1
    for x, y in ring_cells:                       # the ring cells are floor too
        ix, iy = int(x), int(y)
        if 0 <= ix < w and 0 <= iy < h:
            m[iy * w + ix] = 1
    return m


def _morph(m, w, h, grow, r=1):
    """Binary dilate (grow=True) / erode with a (2r+1)^2 square."""
    out = bytearray(w * h)
    for y in range(h):
        for x in range(w):
            hit = not grow
            for dy in range(-r, r + 1):
                yy = y + dy
                for dx in range(-r, r + 1):
                    xx = x + dx
                    v = m[yy * w + xx] if (0 <= xx < w and 0 <= yy < h) else 0
                    if grow and v:
                        hit = True
                        break
                    if not grow and not v:
                        hit = False
                        break
                if hit == grow:
                    break
            out[y * w + x] = 1 if hit else 0
    return out


def _bbox_crop(m, w, h, pad):
    idx = [i for i in range(w * h) if m[i]]
    if not idx:
        return None
    xs = [i % w for i in idx]
    ys = [i // w for i in idx]
    x0, x1 = max(0, min(xs) - pad), min(w - 1, max(xs) + pad)
    y0, y1 = max(0, min(ys) - pad), min(h - 1, max(ys) + pad)
    cw, ch = x1 - x0 + 1, y1 - y0 + 1
    c = bytearray(cw * ch)
    for y in range(ch):
        c[y * cw:(y + 1) * cw] = m[(y + y0) * w + x0:(y + y0) * w + x0 + cw]
    return c, cw, ch, x0, y0


def clean_room(m, w, h):
    """Open (drop 1-cell spurs/jaggies), close, fill holes (furniture islands), keep the biggest blob."""
    cr = _bbox_crop(m, w, h, 3)
    if not cr:
        return m
    c, cw, ch, x0, y0 = cr
    c = _morph(_morph(c, cw, ch, True), cw, ch, False)          # close
    # fill holes: flood the outside from the crop border; everything not reached is room
    outside = bytearray(cw * ch)
    dq = deque((x, y) for x in range(cw) for y in (0, ch - 1))
    dq.extend((x, y) for y in range(ch) for x in (0, cw - 1))
    while dq:
        x, y = dq.popleft()
        i = y * cw + x
        if outside[i] or c[i]:
            continue
        outside[i] = 1
        for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if 0 <= nx < cw and 0 <= ny < ch:
                dq.append((nx, ny))
    c = bytearray(0 if outside[i] else 1 for i in range(cw * ch))
    # biggest 4-connected component
    lab = [0] * (cw * ch)
    best, bestn, cur = 0, 0, 0
    for i0 in range(cw * ch):
        if c[i0] and not lab[i0]:
            cur += 1
            n = 0
            dq = deque([i0])
            lab[i0] = cur
            while dq:
                i = dq.popleft()
                n += 1
                x, y = i % cw, i // cw
                for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                    if 0 <= nx < cw and 0 <= ny < ch:
                        j = ny * cw + nx
                        if c[j] and not lab[j]:
                            lab[j] = cur
                            dq.append(j)
            if n > bestn:
                best, bestn = cur, n
    out = bytearray(w * h)
    for y in range(ch):
        for x in range(cw):
            if best and lab[y * cw + x] == best:
                out[(y + y0) * w + x + x0] = 1
    return out


def label_anchor(m, w, h):
    """Pole of inaccessibility on the cell mask (2-pass chamfer distance) -> (cx, cy) cells."""
    cr = _bbox_crop(m, w, h, 1)
    if not cr:
        return None
    c, cw, ch, x0, y0 = cr
    INF = 10 ** 6
    dist = [0 if not c[i] else INF for i in range(cw * ch)]
    for y in range(ch):
        for x in range(cw):
            i = y * cw + x
            if dist[i]:
                v = dist[i]
                if x > 0: v = min(v, dist[i - 1] + 3)
                if y > 0: v = min(v, dist[i - cw] + 3)
                if x > 0 and y > 0: v = min(v, dist[i - cw - 1] + 4)
                if x < cw - 1 and y > 0: v = min(v, dist[i - cw + 1] + 4)
                dist[i] = v
    for y in range(ch - 1, -1, -1):
        for x in range(cw - 1, -1, -1):
            i = y * cw + x
            if dist[i]:
                v = dist[i]
                if x < cw - 1: v = min(v, dist[i + 1] + 3)
                if y < ch - 1: v = min(v, dist[i + cw] + 3)
                if x < cw - 1 and y < ch - 1: v = min(v, dist[i + cw + 1] + 4)
                if x > 0 and y < ch - 1: v = min(v, dist[i + cw - 1] + 4)
                dist[i] = v
    i = max(range(cw * ch), key=lambda k: dist[k])
    return (i % cw + x0 + 0.5, i // cw + y0 + 0.5)


# Room type from the (user-given) name — drives the small label icon in the card.
ROOM_TYPES = [
    ("bathroom", ("bad", "bath", "wc", "toilet", "dusch", "shower", "restroom")),
    ("kitchen", ("küche", "kueche", "kuche", "kitchen", "cuisine")),
    ("bedroom", ("schlaf", "bed", "master", "kinder", "kid", "child", "gäste", "gaeste", "guest", "nursery")),
    ("living", ("wohn", "living", "lounge", "salon")),
    ("hallway", ("flur", "diele", "gang", "hall", "corridor", "entr", "eingang")),
    ("dining", ("ess", "dining")),
    ("study", ("büro", "buero", "office", "arbeit", "study")),
]


def room_type(name):
    n = (name or "").lower()
    if not n or n.startswith("default") or n.startswith("room "):
        return None
    for t, keys in ROOM_TYPES:
        if any(k in n for k in keys):
            return t
    return None


# App-style flat pastels (light theme; the card has the matching dark-theme set by index).
FP_FILLS = [(0x9C, 0xC7, 0xF2), (0xF7, 0xD3, 0x8C), (0xA8, 0xDD, 0xB5), (0xF4, 0xB4, 0xA8),
            (0xC9, 0xB6, 0xEC), (0x8F, 0xD8, 0xD2), (0xF5, 0xC0, 0xDC), (0xD7, 0xE3, 0x98)]
FP_WALL = (0x3A, 0x41, 0x4C)
FP_DOOR = (0xE8, 0xEB, 0xEF)


def grow_rooms(masks, free, w, h, max_cells):
    """Multi-source BFS: each room claims unowned FREE cells within max_cells steps of its own
    outline (4-connected, so it cannot jump a wall). Ties go to whoever arrives first."""
    owner = [0] * (w * h)
    dist = [0] * (w * h)
    dq = deque()
    for pid, m in masks.items():
        for i in range(w * h):
            if m[i] and not owner[i]:
                owner[i] = pid
                dq.append(i)
    while dq:
        i = dq.popleft()
        if dist[i] >= max_cells:
            continue
        x, y = i % w, i // w
        for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if 0 <= nx < w and 0 <= ny < h:
                j = ny * w + nx
                if not owner[j] and free[j]:
                    owner[j] = owner[i]
                    dist[j] = dist[i] + 1
                    dq.append(j)
    return {pid: bytearray(1 if owner[i] == pid else 0 for i in range(w * h)) for pid in masks}


def build_device_rooms(areas, plan, w, h, x_min, y_min, res, base, free=None):
    """Device areas -> (rooms_out, room_masks{device_id: mask}, doors_out)."""
    to_cell = lambda x, y: ((x - x_min) / res, (y - y_min) / res)          # noqa: E731
    to_m = lambda gx, gy: (x_min + gx * res, y_min + gy * res)             # noqa: E731
    rooms_out, masks = [], {}
    raw = {}
    for a in areas:
        m = fill_ring([to_cell(x, y) for (x, y) in a["outline"]], w, h)
        if sum(m) >= 20:
            raw[a["id"]] = m
    if free is not None and ROOM_GROW_CELLS:
        raw = grow_rooms(raw, free, w, h, ROOM_GROW_CELLS)
    for a in sorted(areas, key=lambda a: a["id"]):
        pid = a["id"]
        if pid not in raw:
            continue
        m = clean_room(raw[pid], w, h)
        if sum(m) < 20:
            continue
        masks[pid] = m
        polys, _ = vectorise(m, w, h, to_m, res, base_deg=base, rdp_cells=ROOM_RDP_CELLS,
                             snap_deg=ROOM_SNAP_DEG, min_edge=ROOM_MIN_EDGE_M, ortho_m=ROOM_ORTHO_M)
        polys.sort(key=lambda p: abs(shoelace(p)), reverse=True)
        pl = plan.get(pid)
        name = (pl[0] if pl else None) or a["name"] or ("Room %d" % (pid - 9))
        centre = pl[1] if pl else (round(a["centre"][0], 4), round(a["centre"][1], 4))
        anc = label_anchor(m, w, h)
        lab = to_m(*anc) if anc else centre
        rooms_out.append({"id": pid - 9, "device_id": pid, "name": name,
                          "type": room_type(name),
                          "center_m": [round(centre[0], 3), round(centre[1], 3)],
                          "label_m": [round(lab[0], 3), round(lab[1], 3)],
                          "area_m2": round(sum(m) * res * res, 1),
                          "device_colour": a["colour"],
                          "polygon": polys[0] if polys else None,
                          "parts": polys[1:6],
                          "src": "device"})
    # rooms present in the .plan but without an outline (plan rewritten, scheme not yet saved)
    have = {r["device_id"] for r in rooms_out}
    for pid, (name, c) in sorted(plan.items()):
        if pid not in have and 10 <= pid < 60:
            rooms_out.append({"id": pid - 9, "device_id": pid, "name": name, "type": room_type(name),
                              "center_m": [c[0], c[1]], "label_m": [c[0], c[1]], "polygon": None,
                              "parts": [], "src": "plan-only"})
    # ---- doors: dedupe the per-area CCandidateDoor jamb pairs; work out which rooms they join
    doors_out, seen = [], set()
    for a in areas:
        for p0, p1 in a["doors"]:
            key = tuple(sorted([(round(p0[0], 2), round(p0[1], 2)), (round(p1[0], 2), round(p1[1], 2))]))
            if key in seen:
                continue
            seen.add(key)
            (ax, ay), (bx, by) = p0, p1
            L = math.hypot(bx - ax, by - ay)
            if L < 0.3 or L > 3.0:
                continue
            # Manhattan-snap the jamb line about its midpoint when within SNAP_DEG of the dominant axis
            ang = math.degrees(math.atan2(by - ay, bx - ax))
            k = round((ang - base) / 90.0)
            tgt = base + 90.0 * k
            mx, my = (ax + bx) / 2, (ay + by) / 2
            if abs(((ang - tgt + 180) % 360) - 180) <= SNAP_DEG:
                t = math.radians(tgt)
                ax, ay = mx - math.cos(t) * L / 2, my - math.sin(t) * L / 2
                bx, by = mx + math.cos(t) * L / 2, my + math.sin(t) * L / 2
            nx, ny = -(by - ay) / L, (bx - ax) / L
            joined = []
            for sgn in (1, -1):
                best = None
                for off in (0.15, 0.25, 0.4):
                    gx, gy = to_cell(mx + sgn * nx * off, my + sgn * ny * off)
                    ix, iy = int(gx), int(gy)
                    if 0 <= ix < w and 0 <= iy < h:
                        for pid, m in masks.items():
                            if m[iy * w + ix]:
                                best = pid
                                break
                    if best:
                        break
                joined.append(best - 9 if best else None)
            if joined[0] is None and joined[1] is None:
                continue
            # the same opening is often listed twice with slightly different jambs (once per
            # room) — keep the first per room pair within 0.35 m
            if any(set(d["rooms"]) == set(joined) and
                   math.hypot((d["a"][0] + d["b"][0]) / 2 - mx, (d["a"][1] + d["b"][1]) / 2 - my) < 0.35
                   for d in doors_out):
                continue
            doors_out.append({"a": [round(ax, 3), round(ay, 3)], "b": [round(bx, 3), round(by, 3)],
                              "width_m": round(L, 2), "rooms": joined})
    return rooms_out, masks, doors_out


def assign_colours(rooms, doors):
    """Palette slot per room, id-stable (a room keeps its colour across edits of OTHER rooms),
    bumped so that two rooms sharing a door never share a colour."""
    adj = {}
    for d in doors:
        a, b = d["rooms"]
        if a and b:
            adj.setdefault(a, set()).add(b)
            adj.setdefault(b, set()).add(a)
    used = {}
    for r in sorted(rooms, key=lambda r: r["id"]):
        slot = (r["id"] - 1) % len(FP_FILLS)
        taken = {used[n] for n in adj.get(r["id"], ()) if n in used}
        k = 0
        while slot in taken and k < len(FP_FILLS):
            slot = (slot + 1) % len(FP_FILLS)
            k += 1
        used[r["id"]] = slot
        r["color_idx"] = slot


def render_floorplan_png(w, h, masks, rooms, doors, x_min, y_min, res, path):
    """Flat app-style PNG (light theme): pastel room fills, a solid dark wall shell, door gaps.
    Pure white = transparent for the card's legacy raster path (it keys pure white)."""
    colour = {r["device_id"]: FP_FILLS[r.get("color_idx", 0)] for r in rooms}
    lab = [0] * (w * h)
    for rid, m in masks.items():
        for i in range(w * h):
            if m[i] and not lab[i]:
                lab[i] = rid
    union = bytearray(1 if v else 0 for v in lab)
    shell = _morph(union, w, h, True, 2)
    door = bytearray(w * h)          # within ~0.16 m of a door line -> threshold, not wall
    for d in doors:
        (ax, ay), (bx, by) = d["a"], d["b"]
        ax, ay, bx, by = (ax - x_min) / res, (ay - y_min) / res, (bx - x_min) / res, (by - y_min) / res
        L2 = ((bx - ax) ** 2 + (by - ay) ** 2) or 1e-9
        for cy in range(int(min(ay, by)) - 4, int(max(ay, by)) + 5):
            for cx in range(int(min(ax, bx)) - 4, int(max(ax, bx)) + 5):
                if not (0 <= cx < w and 0 <= cy < h):
                    continue
                px, py = cx + 0.5, cy + 0.5
                t = max(0.0, min(1.0, ((px - ax) * (bx - ax) + (py - ay) * (by - ay)) / L2))
                if math.hypot(px - ax - t * (bx - ax), py - ay - t * (by - ay)) <= 3.2:
                    door[cy * w + cx] = 1
    grid = []
    for y in range(h - 1, -1, -1):
        row = bytearray()
        for x in range(w):
            i = y * w + x
            if lab[i]:
                row += bytes(colour.get(lab[i], FP_DOOR))
            elif shell[i]:
                row += bytes(FP_DOOR if door[i] else FP_WALL)
            else:
                row += b"\xff\xff\xff"
        grid.append(row)
    write_png(path, w * SCALE, h * SCALE, upscale_aa(grid, w, h, SCALE))


def render_raster_png(w, h, cells, masks, rooms, path):
    tint_of = {}
    for r in rooms:
        m = masks.get(r["device_id"])
        if m is None:
            continue
        t = TINTS[(r["id"] - 1) % len(TINTS)]
        for i in range(w * h):
            if m[i] and i not in tint_of:
                tint_of[i] = t
    grid = []
    for y in range(h - 1, -1, -1):
        row = bytearray()
        for x in range(w):
            i = y * w + x
            c = cells[i]
            if c == 0:
                row += bytes((255, 255, 255))        # unknown -> white (keyed transparent)
            elif not FREE(c):
                row += bytes((120, 120, 120))                  # occupied -> grey
            else:
                row += bytes(tint_of.get(i, (35, 35, 35)))     # floor -> room tint
        grid.append(row)
    write_png(path, w * SCALE, h * SCALE, upscale_aa(grid, w, h, SCALE))


def legacy_rooms(cells, w, h, x_min, y_min, res, room_list):
    """PRE-fallback: geodesic BFS from room centres (only used when the scheme file
    carries no CAreaGeneration outlines). Returns room_of[] (index into room_list or -1)."""
    centers = [(int((r["center"][0] - x_min) / res), int((r["center"][1] - y_min) / res)) for r in room_list]

    def local_free_count(sx, sy, cap=MIN_SEED_CELLS):
        seen = {(sx, sy)}
        dq2 = deque([(sx, sy)])
        n = 0
        while dq2 and n < cap:
            x, y = dq2.popleft()
            n += 1
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nx, ny = x + dx, y + dy
                if (nx, ny) not in seen and 0 <= nx < w and 0 <= ny < h and FREE(cells[ny * w + nx]):
                    seen.add((nx, ny))
                    dq2.append((nx, ny))
        return n

    def find_seed(cx, cy, require_big):
        for rad in range(0, 20):
            for ddx in range(-rad, rad + 1):
                for ddy in range(-rad, rad + 1):
                    nx, ny = cx + ddx, cy + ddy
                    if 0 <= nx < w and 0 <= ny < h and FREE(cells[ny * w + nx]) \
                            and (not require_big or local_free_count(nx, ny) >= MIN_SEED_CELLS):
                        return (nx, ny)
        return None

    room_of = [-1] * (w * h)
    dq = deque()
    for ri, (cx, cy) in enumerate(centers):
        seed = find_seed(cx, cy, True) or find_seed(cx, cy, False)
        if seed and room_of[seed[1] * w + seed[0]] == -1:
            room_of[seed[1] * w + seed[0]] = ri
            dq.append(seed)
    while dq:
        x, y = dq.popleft()
        ri = room_of[y * w + x]
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = x + dx, y + dy
            if 0 <= nx < w and 0 <= ny < h:
                j = ny * w + nx
                if room_of[j] == -1 and FREE(cells[j]):
                    room_of[j] = ri
                    dq.append((nx, ny))
    return room_of


def _pull(remote, local):
    subprocess.run(["python3", os.path.join(L60_DIR, "l60_scp.py"), "REMOTE:" + remote, local],
                   env=dict(os.environ, L60_WIN="40"), capture_output=True, timeout=60, check=True)
    with open(local, "rb") as f:
        return f.read()


SCHEME_PATH = "/userdata/log/scheme_data.info1"
STATE_PATH = os.path.join(L60_DIR, ".vac_map_inputs.md5")


def fetch_inputs(wait_change=0.0):
    """-> (scheme_bytes|None, plan_bytes|None, md5, changed). With wait_change>0 (after a live room edit),
    poll the device until the plan/scheme differ from what the LAST render used: the robot
    re-segments and re-saves some seconds after DP170+MAP_SAVE, and rendering before that is how
    the UI would otherwise show stale pre-edit rooms (or a half-updated mix of new plan + old grid)."""
    import hashlib
    try:
        last = open(STATE_PATH).read().strip()
    except OSError:
        last = ""
    t0 = time.time()
    while True:
        scheme = plan = None
        try:
            scheme = _pull(SCHEME_PATH, "/tmp/l60_scheme.bin")
        except Exception as e:  # noqa: BLE001
            print("scheme pull failed: %s" % e, flush=True)
        try:
            plan = _pull(PLAN_PATH, "/tmp/l60_plan.bin")
        except Exception as e:  # noqa: BLE001
            print("plan pull failed: %s" % e, flush=True)
        hsh = hashlib.md5((scheme or b"") + b"|" + (plan or b"")).hexdigest()
        if wait_change <= 0 or (hsh != last and scheme) or time.time() - t0 > wait_change:
            if wait_change > 0:
                print("inputs %s after %.0fs" % ("changed" if hsh != last else "UNCHANGED (timeout)",
                                                time.time() - t0), flush=True)
            return scheme, plan, hsh, hsh != last
        time.sleep(4)


def main():
    import argparse
    ap = argparse.ArgumentParser(description="Render vacuum_map.{png,json} from the L60's own files.")
    ap.add_argument("host", nargs="?", default=HOST)
    ap.add_argument("--scheme", help="local scheme_data.info1 (offline render, no device access)")
    ap.add_argument("--plan", help="local customer_map_list_path.plan (offline render)")
    ap.add_argument("--out-dir", help="write vacuum_map.{png,json} here instead of /config/www/l60")
    ap.add_argument("--wait-change", type=float, default=0.0,
                    help="after a room edit: poll the device up to N s for new plan/scheme files")
    ap.add_argument("--edit-ref", help="opaque token of the edit that triggered this render (echoed to the JSON)")
    ap.add_argument("--edit-op", help="rename/merge/divide/reset (echoed to the JSON)")
    ap.add_argument("--v3", action="store_true",
                    help="ALSO write vacuum_map_v3.json: the same map + an 'fp3' block (grid-faithful "
                         "floor plan, l60_floorplan_v3.py) for the card's vac_overlay.style: 'v3'. "
                         "The default vacuum_map.{png,json} are written exactly as before.")
    args = ap.parse_args()
    out_png, out_json = OUT_PNG, OUT_JSON
    if args.out_dir:
        out_png = os.path.join(args.out_dir, "vacuum_map.png")
        out_json = os.path.join(args.out_dir, "vacuum_map.json")

    in_hash, changed = None, None
    if args.scheme:
        scheme = open(args.scheme, "rb").read()
        plan_b = open(args.plan, "rb").read() if args.plan else None
    else:
        # NEVER opens :6000 — the bridge owns the single MRPT client slot and concurrent connects
        # can wedge everest-server's CEntityTcp::closeThreads().
        scheme, plan_b, in_hash, changed = fetch_inputs(args.wait_change)
    grid = None
    if scheme:
        try:
            grid = parse_grid(scheme)
            try:
                import pickle
                pickle.dump(grid, open("/tmp/l60_last_grid.pkl", "wb"))
            except Exception:  # noqa: BLE001
                pass
        except Exception as e:  # noqa: BLE001
            print("scheme grid parse failed: %s" % e, flush=True)
    if grid is None:
        import pickle
        with open("/tmp/l60_last_grid.pkl", "rb") as f:     # raises -> supervisor logs FAILED
            grid = pickle.load(f)
        print("using the bridge's cached grid (scheme file unavailable)", flush=True)
    w, h, x_min, x_max, y_min, y_max, res, cells = grid
    plan = parse_plan(plan_b) if plan_b else {}
    areas = parse_areas(scheme) if scheme else []

    to_m = lambda gx, gy: (x_min + gx * res, y_min + gy * res)   # noqa: E731  corner (x,y) = cell lower-left
    free_mask = bytearray(1 if FREE(cells[i]) else 0 for i in range(w * h))
    walls, base = vectorise(free_mask, w, h, to_m, res)

    if areas:
        rooms_out, masks, doors = build_device_rooms(areas, plan, w, h, x_min, y_min, res, base, free_mask)
        src = "device-areas"
    else:
        # fallback: centre-seeded BFS from device plan centres (empty if plan unavailable)
        room_list = [{"id": pid - 9, "name": n, "center": c} for pid, (n, c) in sorted(plan.items())]
        room_of = legacy_rooms(cells, w, h, x_min, y_min, res, room_list)
        rooms_out, masks, doors = [], {}, []
        for ri, r in enumerate(room_list):
            m = bytearray(1 if room_of[i] == ri else 0 for i in range(w * h))
            polys, _ = vectorise(m, w, h, to_m, res, base_deg=base)
            polys.sort(key=lambda p: abs(shoelace(p)), reverse=True)
            masks[r["id"] + 9] = m
            rooms_out.append({"id": r["id"], "device_id": r["id"] + 9, "name": r["name"],
                              "type": room_type(r["name"]), "center_m": list(r["center"]),
                              "label_m": list(r["center"]), "polygon": polys[0] if polys else None,
                              "parts": polys[1:6], "src": "centre-bfs"})
        src = "centre-bfs"
    assign_colours(rooms_out, doors)
    # Render tinted occupancy-raster PNG (free floor per room, grey walls, white unknown). Rooms come
    # from the device's own outlines (masks), not the old centre flood. render_floorplan_png() (the
    # flat app-style variant) is kept but not used.
    render_raster_png(w, h, cells, masks, rooms_out, out_png)
    meta = {"width": w, "height": h, "resolution_m": res,
            "x_min": x_min, "y_min": y_min, "x_max": x_max, "y_max": y_max,
            "source": "scheme+" + src, "rooms_source": src, "fp_version": 1, "ts": time.time(),
            "row0": "y_min", "png_top": "y_max",   # be explicit — this pair caused a 5 m pose error
            "map_id": MAP_ID,
            "id_space": "rooms[].id = DP152/DP170 room id = device plan id - 9",
            "wall_axis_deg": round(base, 2),
            "walls": walls,
            "doors": doors,
            "rooms": rooms_out}
    if args.edit_ref:
        # the map card polls for THIS token; edit_applied=false = the device's room table did not
        # change within --wait-change (edit rejected, e.g. merging non-adjacent rooms)
        meta.update({"edit_ref": args.edit_ref, "edit_op": args.edit_op,
                     "edit_applied": bool(changed) if changed is not None else None})
    tmp = out_json + ".tmp"
    with open(tmp, "w") as f:
        json.dump(meta, f)
    os.replace(tmp, out_json)                      # atomic: the card never reads a half file
    if args.v3 and areas:
        # opt-in v3 plan separate file, so the live look never changes unless the card
        # is pointed at it. Any failure here must not cost the default render above.
        try:
            import l60_floorplan_v3 as V3
            fp3 = V3.build_v3(cells, w, h, x_min, y_min, res, areas, base, label_fn=label_anchor)
            fp3 = {k: v for k, v in fp3.items() if not k.startswith("_")}
            out_v3 = os.path.join(os.path.dirname(out_json), "vacuum_map_v3.json")
            tmp3 = out_v3 + ".tmp"
            with open(tmp3, "w") as f:
                # raw occupancy for the vacuum card one signed byte per cell, row 0 = y_min,
                # > 0 free, < 0 occupied, 0 unknown, size = certainty. zlib + base64.
                import base64, zlib
                json.dump(dict(meta, fp3=fp3, grid=base64.b64encode(zlib.compress(bytes(cells), 9)).decode()), f)
            os.replace(tmp3, out_v3)
            print("v3 -> %s (%d wall loops, %d rooms, %d doors, %d clutter islands filled)" % (
                out_v3, len(fp3["floor"]), len(fp3["rooms"]), len(fp3["doors"]), fp3["clutter_filled"]), flush=True)
        except Exception as e:  # noqa: BLE001
            print("v3 plan failed: %s" % e, flush=True)
    if in_hash:
        try:
            open(STATE_PATH, "w").write(in_hash)
        except OSError:
            pass
    print("map %dx%d -> %s + %s (%s: %d rooms %s, %d doors, %d wall loops, axis %.1f deg)" % (
        w, h, out_png, out_json, src, len(rooms_out),
        [(r["id"], r["name"]) for r in rooms_out], len(doors), len(walls), base), flush=True)


if __name__ == "__main__":
    main()
