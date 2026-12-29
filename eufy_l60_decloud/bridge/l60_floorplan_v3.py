#!/usr/bin/env python3
"""l60_floorplan_v3.py — "v3" vacuum floor plan: the app look (flat room fills, crisp walls, doors,
labels) with the geometric FIDELITY of the occupancy grid.

Draws walls directly from the occupancy grid rather than simplified room outlines so architectural
features (alcoves, niches, and doorway openings) are preserved accurately:

  floor   = observed-free cells reachable from the rooms without crossing a (pin-hole sealed) wall;
            furniture speckle (small compact islands with no unknown interior) is filled back in
  walls   = sub-cell marching-squares contour of the lightly blurred floor mask, simplified with a
            small RDP epsilon; only long runs within a few degrees of the dominant axes are snapped,
            short and diagonal features stay exactly as scanned
  rooms   = device outlines are only the SEEDS (identity, names, tap targets): every floor cell goes
            to the geodesically nearest room (4-connected, never through a wall), the partition is
            vectorised slightly past the walls and the card clips it to the floor path, so each fill
            follows the scanned walls (alcoves, niches) exactly
  doors   = device door records, re-measured on the grid (the opening is extended to where floor
            stops on each side), plus narrow seams between rooms the device did not list

Pure stdlib: runs on the HA box (no numpy). fast on typical home grids.
build_v3(...) -> dict, stored in the map JSON under "fp3" (only when the refresh runs with --v3).
"""
import math
from collections import deque

FREE = lambda c: (0 < c < 110) or c == 127   # noqa: E731  (same class as l60_map_refresh)
OCC = lambda c: c >= 110 and c != 127         # noqa: E731

CLUTTER_MAX_DIM_M = 0.55     # an island whose bbox is smaller than this in BOTH axes …
CLUTTER_MAX_AREA_M2 = 0.20   # … and covers less than this is furniture speckle -> floor
CLUTTER_MAX_UNKNOWN = 0.35   # islands mostly UNKNOWN inside are solid structure (closets, shafts)
RDP_M = 0.03                 # simplification tolerance for everything that is NOT a long axis run
DOOR_MAX_M = 1.6
DOOR_EXTEND_M = 0.22         # a device jamb pair may be re-measured this much wider per side
ROOM_PAD_CELLS = 3
WEAK_OPEN_CELLS = 7          # …and weak-free slots narrower than 0.35 m
BUMP_SPAN_M = 1.2            # furniture against a wall: a run leaves its line into the room for <= this …
BUMP_DEPTH_M = 0.45          # … at most this deep, and returns to the same line (+- BUMP_LINE_TOL_M)
BUMP_LINE_TOL_M = 0.075
BUMP_CELLS = 5               # wall protrusions thinner than 0.25 m …
BUMP_MAX_M = 0.3             # … and at most this long …
BUMP_MAX_M2 = 0.05           # … and this big are scan/furniture bumps, not wall features
OPEN_CELLS = 4               # floor slots narrower than 4 cells (0.2 m) are wall cavities, not rooms
RUN_TOL_M = 0.05             # a wall run may wobble +-this about its axis line (scan jitter)…
RUN_MIN_M = 0.45             # …and becomes one straight axis-aligned segment when at least this long
DOOR_PUNCH_M = 0.10          # half-thickness of the strip forced open along a device door line           # room partition polygons reach this far past the floor (card clips)


# ------------------------------------------------------------------------------------------------
def _nbr4(i, w, h):
    x, y = i % w, i // w
    if x > 0: yield i - 1
    if x < w - 1: yield i + 1
    if y > 0: yield i - w
    if y < h - 1: yield i + w


def _dilate(m, w, h):
    out = bytearray(m)
    for i in range(w * h):
        if m[i]:
            x, y = i % w, i // w
            for dy in (-1, 0, 1):
                yy = y + dy
                if 0 <= yy < h:
                    for dx in (-1, 0, 1):
                        xx = x + dx
                        if 0 <= xx < w:
                            out[yy * w + xx] = 1
    return out


def _erode(m, w, h):
    inv = bytearray(0 if v else 1 for v in m)
    d = _dilate(inv, w, h)
    return bytearray(0 if v else 1 for v in d)


def _minmax_sq(m, w, h, k, off, grow):
    """Separable k-wide min (erode) / max (dilate) with window [x+off, x+off+k-1]."""
    tmp = bytearray(w * h)
    for y in range(h):
        r = y * w
        for x in range(w):
            v = 0 if grow else 1
            for dx in range(off, off + k):
                xx = x + dx
                c = m[r + xx] if 0 <= xx < w else 0
                if grow and c:
                    v = 1
                    break
                if not grow and not c:
                    v = 0
                    break
            tmp[r + x] = v
    out = bytearray(w * h)
    for y in range(h):
        for x in range(w):
            v = 0 if grow else 1
            for dy in range(off, off + k):
                yy = y + dy
                c = tmp[yy * w + x] if 0 <= yy < h else 0
                if grow and c:
                    v = 1
                    break
                if not grow and not c:
                    v = 0
                    break
            out[y * w + x] = v
    return out


def _open(m, w, h, k):
    """Morphological opening with a k x k square: removes floor narrower than k cells, keeps
    axis-aligned corners and everything wider exactly."""
    if k <= 1:
        return bytearray(m)
    e = _minmax_sq(m, w, h, k, 0, False)
    return bytearray(a & b for a, b in zip(_minmax_sq(e, w, h, k, -(k - 1), True), m))


def _components(mask, w, h):
    """4-connected components of mask -> list of index lists."""
    lab = bytearray(w * h)
    comps = []
    for s in range(w * h):
        if mask[s] and not lab[s]:
            lab[s] = 1
            dq, comp = deque([s]), []
            while dq:
                i = dq.popleft()
                comp.append(i)
                for j in _nbr4(i, w, h):
                    if mask[j] and not lab[j]:
                        lab[j] = 1
                        dq.append(j)
            comps.append(comp)
    return comps


def _fill_ring(ring, w, h):
    """Even-odd scanline fill of a closed ring in float cell coords (x right, y up = row index)."""
    m = bytearray(w * h)
    n = len(ring)
    if n < 3:
        return m
    ys = [p[1] for p in ring]
    for cy in range(max(0, int(min(ys))), min(h - 1, int(max(ys)) + 1) + 1):
        yc = cy + 0.5
        xs = []
        for k in range(n):
            ax, ay = ring[k]
            bx, by = ring[(k + 1) % n]
            if (ay > yc) != (by > yc):
                xs.append(ax + (yc - ay) * (bx - ax) / (by - ay))
        xs.sort()
        for j in range(0, len(xs) - 1, 2):
            a, b = int(math.ceil(xs[j] - 0.5)), int(math.floor(xs[j + 1] - 0.5))
            for cx in range(max(0, a), min(w - 1, b) + 1):
                m[cy * w + cx] = 1
    return m


# ---- 1. floor mask ---------------------------------------------------------------------------
def floor_mask(cells, w, h, seeds, res, punch=None):
    """-> (floor bytearray, clutter list). seeds = iterable of cell indices known to be inside rooms.
    punch = cell indices forced to floor (the device's own door openings: the grid often keeps a
    soft 129 room-border line, or an open door leaf, across a doorway)."""
    free = bytearray(1 if FREE(c) else 0 for c in cells)
    occ = bytearray(1 if OCC(c) else 0 for c in cells)
    for i in (punch or ()):
        free[i], occ[i] = 1, 0
    # seal pin-holes in walls for the REACHABILITY test only (closing = dilate then erode)
    sealed = _erode(_dilate(occ, w, h), w, h)
    passable = bytearray(1 if (free[i] and not sealed[i]) else 0 for i in range(w * h))
    reach = bytearray(w * h)
    dq = deque(i for i in seeds if passable[i])
    for i in dq:
        reach[i] = 1
    while dq:
        i = dq.popleft()
        for j in _nbr4(i, w, h):
            if passable[j] and not reach[j]:
                reach[j] = 1
                dq.append(j)
    # give back the free cells the sealing ate next to reached floor (never across a real wall)
    near = _dilate(reach, w, h)
    floor = bytearray(1 if (free[i] and near[i]) else 0 for i in range(w * h))
    # 1-cell spurs / notches: majority vote on the 3x3 (keeps anything >= 2 cells wide)
    maj = bytearray(floor)
    for y in range(1, h - 1):
        for x in range(1, w - 1):
            i = y * w + x
            s = (floor[i - w - 1] + floor[i - w] + floor[i - w + 1] + floor[i - 1] + floor[i + 1] +
                 floor[i + w - 1] + floor[i + w] + floor[i + w + 1])
            if floor[i] and s <= 2:
                maj[i] = 0
            elif not floor[i] and s >= 7 and not occ[i]:
                maj[i] = 1
    floor = maj
    # slots narrower than OPEN_CELLS (scan seeping into wall cavities / between furniture and wall)
    floor = _open(floor, w, h, OPEN_CELLS)
    # wider slots made only of WEAK free (value < 77: seen through a gap, never driven) are wall
    # cavities too; confident floor keeps every niche >= OPEN_CELLS
    wide = _open(floor, w, h, WEAK_OPEN_CELLS)
    floor = bytearray(1 if (floor[i] and (wide[i] or not (0 < cells[i] < 77))) else 0 for i in range(w * h))
    # small bumps on walls (furniture feet, door stops, scan blips against a wall): non-floor
    # protrusions thinner than BUMP_CELLS that are short and small; filled only when the floor
    # around them is ONE piece (a bump) — never when they separate two floors (a thin wall)
    notf = bytearray(0 if v else 1 for v in floor)
    thick = _open(notf, w, h, BUMP_CELLS)
    resid = bytearray(1 if (notf[i] and not thick[i]) else 0 for i in range(w * h))
    for comp in _components(resid, w, h):
        xs = [i % w for i in comp]
        ys = [i // w for i in comp]
        ext = max(max(xs) - min(xs) + 1, max(ys) - min(ys) + 1) * res
        if ext > BUMP_MAX_M or len(comp) * res * res > BUMP_MAX_M2:
            continue
        cs = set(comp)
        ring = set()
        for i in comp:
            for j in _nbr4(i, w, h):
                if j not in cs and floor[j]:
                    ring.add(j)
            x, y = i % w, i // w
            for dx, dy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                xx, yy = x + dx, y + dy
                if 0 <= xx < w and 0 <= yy < h and floor[yy * w + xx]:
                    ring.add(yy * w + xx)
        # connectedness of the ring (8-conn)
        if not ring:
            continue
        start = next(iter(ring))
        seen, dq = {start}, deque([start])
        while dq:
            i = dq.popleft()
            x, y = i % w, i // w
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    j = (y + dy) * w + x + dx
                    if j in ring and j not in seen:
                        seen.add(j)
                        dq.append(j)
        if len(seen) == len(ring):
            for i in comp:
                floor[i] = 1
    # islands: non-floor components not touching the grid border / the outside
    notf = bytearray(0 if v else 1 for v in floor)
    clutter = []
    for comp in _components(notf, w, h):
        xs = [i % w for i in comp]
        ys = [i // w for i in comp]
        if min(xs) == 0 or min(ys) == 0 or max(xs) == w - 1 or max(ys) == h - 1:
            continue                                    # the outside (+ everything wall-attached)
        dx, dy = (max(xs) - min(xs) + 1) * res, (max(ys) - min(ys) + 1) * res
        area = len(comp) * res * res
        unk = sum(1 for i in comp if cells[i] == 0) / float(len(comp))
        small = max(dx, dy) <= CLUTTER_MAX_DIM_M and area <= CLUTTER_MAX_AREA_M2
        if small and unk <= CLUTTER_MAX_UNKNOWN:
            for i in comp:
                floor[i] = 1
            clutter.append({"x": min(xs), "y": min(ys), "dx": round(dx, 2), "dy": round(dy, 2)})
    # drop floor components no room seed reaches (scan leaks behind walls)
    seedset = set(seeds)
    for comp in _components(floor, w, h):
        if not any(i in seedset for i in comp):
            for i in comp:
                floor[i] = 0
    return floor, clutter


# ---- 2. marching squares -----------------------------------------------------------------------
def _blur(m, w, h):
    """[1 2 1] x [1 2 1] / 16 on a (w+2)x(h+2) zero-padded copy -> list of floats, padded."""
    W, H = w + 2, h + 2
    src = [0.0] * (W * H)
    for y in range(h):
        row = (y + 1) * W + 1
        for x in range(w):
            if m[y * w + x]:
                src[row + x] = 1.0
    tmp = [0.0] * (W * H)
    for y in range(H):
        r = y * W
        for x in range(1, W - 1):
            tmp[r + x] = (src[r + x - 1] + 2 * src[r + x] + src[r + x + 1]) * 0.25
    out = [0.0] * (W * H)
    for y in range(1, H - 1):
        r = y * W
        for x in range(W):
            out[r + x] = (tmp[r - W + x] + 2 * tmp[r + x] + tmp[r + W + x]) * 0.25
    return out, W, H


# edges: 0 bottom (c0-c1), 1 right (c1-c2), 2 top (c2-c3), 3 left (c3-c0);
# corners c0 (0,0) c1 (1,0) c2 (1,1) c3 (0,1)
_EMID = {0: (0.5, 0.0), 1: (1.0, 0.5), 2: (0.5, 1.0), 3: (0.0, 0.5)}
_CORN = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
_ESHARE = {(0, 1): 1, (1, 2): 2, (2, 3): 3, (0, 3): 0}


def _pairs(case, centre_in):
    if case in (0, 15):
        return []
    if case == 5:
        return [(0, 1), (2, 3)] if centre_in else [(3, 0), (1, 2)]
    if case == 10:
        return [(3, 0), (1, 2)] if centre_in else [(0, 1), (2, 3)]
    ins = [(case >> k) & 1 for k in range(4)]
    edges = [e for e in range(4) if ins[e] != ins[(e + 1) % 4]]
    return [tuple(edges)]


def _orient(a, b, case):
    """Direct the segment a->b so that inside (>= iso) is on the LEFT."""
    ins = [(case >> k) & 1 for k in range(4)]
    px, py = _EMID[a]
    qx, qy = _EMID[b]
    key = tuple(sorted((a, b)))
    if key in _ESHARE:
        cidx = _ESHARE[key]
    else:                       # opposite edges: any corner works (both on a side share state)
        cidx = 0
    cx, cy = _CORN[cidx]
    cross = (qx - px) * (cy - py) - (qy - py) * (cx - px)
    left = cross > 0
    return (a, b) if left == bool(ins[cidx]) else (b, a)


def contours(field, W, H, iso=0.5):
    """Oriented closed loops (inside on the left = CCW outer rings, CW holes) in padded-lattice coords."""
    nxt = {}
    pos = {}

    def ekey(x, y, e):
        if e == 0: return (0, x, y)
        if e == 2: return (0, x, y + 1)
        if e == 3: return (1, x, y)
        return (1, x + 1, y)

    def epos(x, y, e, v):
        if e == 0:
            a, b, ax, ay, bx, by = v[0], v[1], x, y, x + 1, y
        elif e == 1:
            a, b, ax, ay, bx, by = v[1], v[2], x + 1, y, x + 1, y + 1
        elif e == 2:
            a, b, ax, ay, bx, by = v[3], v[2], x, y + 1, x + 1, y + 1
        else:
            a, b, ax, ay, bx, by = v[0], v[3], x, y, x, y + 1
        t = 0.5 if a == b else (iso - a) / (b - a)
        t = min(1.0, max(0.0, t))
        return (ax + (bx - ax) * t, ay + (by - ay) * t)

    for y in range(H - 1):
        for x in range(W - 1):
            v = (field[y * W + x], field[y * W + x + 1], field[(y + 1) * W + x + 1], field[(y + 1) * W + x])
            case = (v[0] > iso) | ((v[1] > iso) << 1) | ((v[2] > iso) << 2) | ((v[3] > iso) << 3)
            if case == 0 or case == 15:
                continue
            ctr = (v[0] + v[1] + v[2] + v[3]) * 0.25 > iso
            for a, b in _pairs(case, ctr):
                a, b = _orient(a, b, case)
                ka, kb = ekey(x, y, a), ekey(x, y, b)
                nxt[ka] = kb
                if ka not in pos:
                    pos[ka] = epos(x, y, a, v)
                if kb not in pos:
                    pos[kb] = epos(x, y, b, v)
    loops = []
    seen = set()
    for k0 in list(nxt):
        if k0 in seen:
            continue
        loop, k = [], k0
        while k not in seen and k in nxt:
            seen.add(k)
            loop.append(pos[k])
            k = nxt[k]
        if len(loop) >= 4:
            loops.append(loop)
    return loops


# ---- 3. feature-preserving simplification ------------------------------------------------------
def _rdp(pts, eps):
    if len(pts) < 3:
        return list(pts)
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    st = [(0, len(pts) - 1)]
    while st:
        a, b = st.pop()
        ax, ay = pts[a]
        bx, by = pts[b]
        L = math.hypot(bx - ax, by - ay) or 1e-12
        best, bi = -1.0, -1
        for i in range(a + 1, b):
            d = abs((bx - ax) * (ay - pts[i][1]) - (ax - pts[i][0]) * (by - ay)) / L
            if d > best:
                best, bi = d, i
        if best > eps:
            keep[bi] = True
            st.append((a, bi))
            st.append((bi, b))
    return [p for p, k in zip(pts, keep) if k]


def _rdp_closed(loop, eps):
    n = len(loop)
    # split at the two mutually farthest-ish points so the result is start-independent
    i0 = 0
    far = max(range(n), key=lambda i: (loop[i][0] - loop[i0][0]) ** 2 + (loop[i][1] - loop[i0][1]) ** 2)
    i1 = max(range(n), key=lambda i: (loop[i][0] - loop[far][0]) ** 2 + (loop[i][1] - loop[far][1]) ** 2)
    a, b = min(far, i1), max(far, i1)
    p1 = _rdp(loop[a:b + 1], eps)
    p2 = _rdp(loop[b:] + loop[:a + 1], eps)
    return p1[:-1] + p2[:-1]


def _area(p):
    return 0.5 * sum(p[i][0] * p[(i + 1) % len(p)][1] - p[(i + 1) % len(p)][0] * p[i][1] for i in range(len(p)))


def axis_runs(pts, base_deg):
    """Dense closed loop -> pieces. ('run', axis, c, i0, i1): points i0..i1 stay within +-RUN_TOL_M
    of one axis-aligned line (axis 0: y'=c, horizontal; 1: x'=c, vertical) and progress
    monotonically along it for >= RUN_MIN_M. ('pt', i): a free point (diagonals, short features).
    Coordinates are in the frame rotated by -base_deg so the dominant walls are x'/y' aligned."""
    n = len(pts)
    ca, sa = math.cos(math.radians(base_deg)), math.sin(math.radians(base_deg))
    q = [(x * ca + y * sa, -x * sa + y * ca) for x, y in pts]
    # start at an extreme point (a corner) so a run is unlikely to straddle the seam
    s0 = min(range(n), key=lambda i: q[i][0] + q[i][1])
    order = list(range(s0, n)) + list(range(0, s0))
    pieces, k = [], 0
    while k < n:
        best = None
        for axis in (0, 1):
            a_, v_ = (0, 1) if axis == 0 else (1, 0)      # along, across
            lo = hi = q[order[k]][v_]
            start = q[order[k]][a_]
            far, sgn, j = start, 0, k
            while j + 1 < n:
                p = q[order[j + 1]]
                nlo, nhi = min(lo, p[v_]), max(hi, p[v_])
                if nhi - nlo > 2 * RUN_TOL_M:
                    break
                d = p[a_] - start
                if sgn == 0 and abs(d) > 0.03:
                    sgn = 1 if d > 0 else -1
                if sgn and (p[a_] - far) * sgn < -0.03:      # walking back = not a straight run
                    break
                if sgn and (p[a_] - far) * sgn > 0:
                    far = p[a_]
                lo, hi = nlo, nhi
                j += 1
            if abs(far - start) >= RUN_MIN_M and (best is None or j > best[1]):
                best = (axis, j)
        if best:
            axis, j = best
            v_ = 1 if axis == 0 else 0
            vals = sorted(q[order[t]][v_] for t in range(k, j + 1))
            pieces.append(["run", axis, vals[len(vals) // 2], k, j])
            k = j + 1
        else:
            pieces.append(["pt", k])
            k += 1
    pieces = merge_bumps(pieces, q, order)
    # merge neighbouring collinear runs (split by a noisy point)
    out = []
    for pc in pieces:
        if out and pc[0] == "run" and out[-1][0] == "run" and out[-1][1] == pc[1] and abs(out[-1][2] - pc[2]) <= 0.035:
            a = out[-1]
            la, lb = a[4] - a[3] + 1, pc[4] - pc[3] + 1
            a[2] = (a[2] * la + pc[2] * lb) / float(la + lb)
            a[4] = pc[4]
            continue
        out.append(pc)
    return out, q, order, (ca, sa)


def _run_dir(pc, q, order):
    axis, i0, i1 = pc[1], pc[3], pc[4]
    a_ = 0 if axis == 0 else 1
    return 1 if q[order[i1]][a_] >= q[order[i0]][a_] else -1


def merge_bumps(pieces, q, order):
    """A wall run that leaves its line INTO the room and comes back to the same line within
    BUMP_SPAN_M (depth <= BUMP_DEPTH_M) had furniture / a scan blob standing against it: merge the
    two runs, dropping the excursion. Excursions away from the room (niches, alcoves, door openings)
    are architectural features and are always kept. Loops have the floor on their LEFT."""
    out, k, n = [], 0, len(pieces)
    while k < n:
        pc = pieces[k]
        if pc[0] != "run":
            out.append(pc)
            k += 1
            continue
        axis, c, s = pc[1], pc[2], _run_dir(pc, q, order)
        a_, v_ = (0, 1) if axis == 0 else (1, 0)
        side = s if axis == 0 else -s                  # sign of (v - c) on the floor side
        end_a = q[order[pc[4]]][a_]
        merged = False
        for j in range(k + 1, n):
            pj = pieces[j]
            if pj[0] != "run" or pj[1] != axis or abs(pj[2] - c) > BUMP_LINE_TOL_M:
                continue
            if _run_dir(pj, q, order) != s:
                break
            if (q[order[pj[3]]][a_] - end_a) * s > BUMP_SPAN_M or (q[order[pj[3]]][a_] - end_a) * s < 0:
                break
            ok = True
            for t in range(pc[4] + 1, pj[3]):
                p = q[order[t]]
                d = (p[v_] - c) * side
                if d < -RUN_TOL_M or d > BUMP_DEPTH_M:
                    ok = False
                    break
            if ok:
                la, lb = pc[4] - pc[3] + 1, pj[4] - pj[3] + 1
                pc = ["run", axis, (c * la + pj[2] * lb) / float(la + lb), pc[3], pj[4]]
                pieces[k] = pc
                del pieces[k + 1:j + 1]
                n = len(pieces)
                merged = True
            break
        if merged:
            continue                                    # try to merge the next bump too
        out.append(pc)
        k += 1
    return out


def fit_loop(pts, base_deg):
    """Dense marching-squares loop -> clean polygon: long near-axis runs become exact axis-aligned
    segments meeting in crisp corners; everything else (diagonals, alcoves, jambs, niches) keeps its
    scanned shape, simplified only by RDP_M."""
    pieces, q, order, (ca, sa) = axis_runs(pts, base_deg)
    back = lambda x, y: (x * ca - y * sa, x * sa + y * ca)   # noqa: E731
    seq, runs = [], []           # seq: [point, kind] kind 'p' free, 'r' run end, 'c' corner
    for pc in pieces:
        if pc[0] == "pt":
            seq.append([q[order[pc[1]]], "p"])
            continue
        _, axis, c, i0, i1 = pc
        a0, a1 = q[order[i0]], q[order[i1]]
        e0, e1 = ((a0[0], c), (a1[0], c)) if axis == 0 else ((c, a0[1]), (c, a1[1]))
        runs.append((len(seq), axis, c))
        seq.append([e0, "r"])
        seq.append([e1, "r"])
    n = len(seq)
    drop = set()
    if len(runs) >= 2:
        for k in range(len(runs)):
            s1, ax1, c1 = runs[k]
            s2, ax2, c2 = runs[(k + 1) % len(runs)]
            if ax1 == ax2:
                continue
            gap = (s2 - (s1 + 1)) % n - 1                 # free points between the two runs
            corner = (c2, c1) if ax1 == 0 else (c1, c2)
            e1, e2 = seq[(s1 + 1) % n][0], seq[s2][0]
            dmax = max(math.hypot(corner[0] - e1[0], corner[1] - e1[1]),
                       math.hypot(corner[0] - e2[0], corner[1] - e2[1]))
            if gap > 6 or dmax > 0.2:
                continue
            seq[(s1 + 1) % n] = [corner, "c"]
            seq[s2] = [corner, "c"]
            t = (s1 + 2) % n
            while t != s2:
                drop.add(t)
                t = (t + 1) % n
    keep = [i for i in range(n) if i not in drop]
    pts2 = [seq[i][0] for i in keep]
    fixed = [seq[i][1] != "p" for i in keep]
    m = len(pts2)
    if not any(fixed):
        res = _rdp_closed(pts2, RDP_M)
    else:
        f0 = fixed.index(True)
        rot = pts2[f0:] + pts2[:f0]
        rf = fixed[f0:] + fixed[:f0]
        res, seg = [], [rot[0]]
        for i in range(1, m + 1):
            p = rot[i % m]
            seg.append(p)
            if rf[i % m]:
                res.extend(_rdp(seg, RDP_M)[:-1])
                seg = [p]
    out = []
    for p in res:
        if out and math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) < 0.004:
            continue
        out.append(p)
    if len(out) > 1 and math.hypot(out[0][0] - out[-1][0], out[0][1] - out[-1][1]) < 0.004:
        out.pop()
    changed = True
    while changed and len(out) > 3:
        changed = False
        for i in range(len(out)):
            a, b, c = out[i - 1], out[i], out[(i + 1) % len(out)]
            cr = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
            L = math.hypot(c[0] - a[0], c[1] - a[1]) or 1e-9
            if abs(cr) / L < 0.004:
                out.pop(i)
                changed = True
                break
    return [back(x, y) for x, y in out]


def vectorise_mask(m, w, h, x_min, y_min, res, base_deg, min_area_m2=0.02):
    f, W, H = _blur(m, w, h)
    out = []
    for lp in contours(f, W, H):
        # padded lattice (x, y) = centre of cell (x-1, y-1) -> metres
        pts = [(x_min + (x - 0.5) * res, y_min + (y - 0.5) * res) for x, y in lp]
        if abs(_area(pts)) < min_area_m2:
            continue
        pts = fit_loop(pts, base_deg)
        if len(pts) < 3 or abs(_area(pts)) < min_area_m2:
            continue
        out.append([[round(x, 3), round(y, 3)] for x, y in pts])
    return out


# ---- 4. rooms ----------------------------------------------------------------------------------
def _door_cuts(doors, w, h, x_min, y_min, res):
    """Door lines as cuts between grid cells: {(i, j)} neighbour pairs (both orders) whose link
    crosses a door line (extended one cell past each jamb), so room colour never spills through a doorway."""
    cut = set()
    for (ax, ay), (bx, by) in doors:
        L = math.hypot(bx - ax, by - ay)
        if L < 0.2:
            continue
        ux, uy = (bx - ax) / L, (by - ay) / L
        ext = res * 1.5
        gx0 = int((min(ax, bx) - x_min) / res) - 3
        gx1 = int((max(ax, bx) - x_min) / res) + 3
        gy0 = int((min(ay, by) - y_min) / res) - 3
        gy1 = int((max(ay, by) - y_min) / res) + 3
        def sd(ix, iy):
            cx, cy = x_min + (ix + 0.5) * res - ax, y_min + (iy + 0.5) * res - ay
            return cx * -uy + cy * ux, cx * ux + cy * uy
        for iy in range(max(0, gy0), min(h, gy1 + 1)):
            for ix in range(max(0, gx0), min(w, gx1 + 1)):
                s0, t0 = sd(ix, iy)
                for jx, jy in ((ix + 1, iy), (ix, iy + 1)):
                    if jx >= w or jy >= h:
                        continue
                    s1, t1 = sd(jx, jy)
                    if (s0 > 0) == (s1 > 0):
                        continue
                    t = t0 + (t1 - t0) * (s0 / (s0 - s1))
                    if -ext <= t <= L + ext:
                        i, j = iy * w + ix, jy * w + jx
                        cut.add((i, j)); cut.add((j, i))
    return cut


def room_partition(floor, w, h, seed_masks, cut=None):
    """Multi-source BFS over floor: seeds = {room_id: mask}. Returns owner list (0 = none).
    cut = neighbour pairs never linked (door lines): rooms meet exactly on the door line.
    A cell claimed by two outlines seeds neither; outline cells beyond a door from the rest of
    that room's outline are dropped as seeds."""
    owner = [0] * (w * h)
    cut = cut or set()
    claims = [0] * (w * h)
    for m in seed_masks.values():
        for i in range(w * h):
            if m[i] and floor[i]:
                claims[i] += 1
    dq = deque()
    for rid, m in seed_masks.items():
        cells = [i for i in range(w * h) if m[i] and floor[i] and claims[i] == 1]
        if cut and cells:
            # keep the outline's door-connected parts: the biggest, plus any >= 0.1 m2 (40 cells)
            inset, seen, parts = set(cells), set(), []
            for c in cells:
                if c in seen:
                    continue
                comp, q = [c], [c]
                seen.add(c)
                while q:
                    k = q.pop()
                    for n in _nbr4(k, w, h):
                        if n in inset and n not in seen and (k, n) not in cut:
                            seen.add(n); comp.append(n); q.append(n)
                parts.append(comp)
            parts.sort(key=len, reverse=True)
            cells = [i for k, comp in enumerate(parts) if k == 0 or len(comp) >= 40 for i in comp]
        for i in cells:
            if not owner[i]:
                owner[i] = rid
                dq.append(i)
    while dq:
        i = dq.popleft()
        for j in _nbr4(i, w, h):
            if floor[j] and not owner[j] and (i, j) not in cut:
                owner[j] = owner[i]
                dq.append(j)
    # floor reached only through a door line (rare): give it to any neighbour
    left = [i for i in range(w * h) if floor[i] and not owner[i]]
    for _ in range(3):
        for i in left:
            if not owner[i]:
                for j in _nbr4(i, w, h):
                    if owner[j]:
                        owner[i] = owner[j]
                        break
    return owner


def snap_door(d, base_deg, tol_deg=15.0):
    """Turn a device door jamb line onto the wall axis about its midpoint when within tol_deg."""
    (ax, ay), (bx, by) = d
    L = math.hypot(bx - ax, by - ay)
    if L < 1e-6:
        return d
    ang = math.degrees(math.atan2(by - ay, bx - ax))
    k = round((ang - base_deg) / 90.0)
    tgt = base_deg + 90.0 * k
    if abs(ang - tgt) > tol_deg:
        return d
    mx, my = (ax + bx) / 2, (ay + by) / 2
    ux, uy = math.cos(math.radians(tgt)), math.sin(math.radians(tgt))
    return [(mx - ux * L / 2, my - uy * L / 2), (mx + ux * L / 2, my + uy * L / 2)]


def _pad_owner(owner, w, h, n):
    """Extend the room partition n cells past the floor (into walls) so the card's clip to the
    floor path — not the room polygon — defines every wall-side edge."""
    own = list(owner)
    front = [i for i in range(w * h) if own[i]]
    for _ in range(n):
        nf = []
        for i in front:
            for j in _nbr4(i, w, h):
                if not own[j]:
                    own[j] = own[i]
                    nf.append(j)
        front = nf
    return own


# ---- 5. doors ----------------------------------------------------------------------------------
def measure_doors(dev_doors, floor, owner, w, h, x_min, y_min, res):
    """Device door jamb pairs -> the real opening on the grid: walk along the jamb line from its
    midpoint until floor stops (both ways). Keeps rooms on each side from the partition."""
    def cell(x, y):
        ix, iy = int((x - x_min) / res), int((y - y_min) / res)
        return iy * w + ix if (0 <= ix < w and 0 <= iy < h) else -1

    def isfloor(x, y):
        i = cell(x, y)
        return i >= 0 and floor[i]

    out = []
    for d in dev_doors:
        (ax, ay), (bx, by) = d
        L = math.hypot(bx - ax, by - ay)
        if L < 0.2:
            continue
        ux, uy = (bx - ax) / L, (by - ay) / L
        mx, my = (ax + bx) / 2, (ay + by) / 2
        nx, ny = -uy, ux
        if not isfloor(mx, my):
            continue
        ends = []
        for s in (-1, 1):
            t = 0.0
            while t < min(DOOR_MAX_M / 2, L / 2 + DOOR_EXTEND_M) and isfloor(mx + s * ux * (t + 0.02), my + s * uy * (t + 0.02)):
                t += 0.02
            ends.append(t)
        width = ends[0] + ends[1]
        if width > DOOR_MAX_M * 1.5:
            continue
        pa = (mx - ux * ends[0], my - uy * ends[0])
        pb = (mx + ux * ends[1], my + uy * ends[1])
        sides = []
        for s in (1, -1):
            r = 0
            for off in (0.15, 0.3, 0.45):
                i = cell(mx + s * nx * off, my + s * ny * off)
                if i >= 0 and owner[i]:
                    r = owner[i]
                    break
            sides.append(r)
        key = (round(pa[0] + pb[0], 1), round(pa[1] + pb[1], 1))
        if any(o["_k"] == key for o in out):
            continue
        out.append({"_k": key, "a": [round(pa[0], 3), round(pa[1], 3)], "b": [round(pb[0], 3), round(pb[1], 3)],
                    "width_m": round(width, 2), "rooms": sides, "src": "device"})
    for o in out:
        o.pop("_k", None)
    return out


# ---- entry point -------------------------------------------------------------------------------
def build_v3(cells, w, h, x_min, y_min, res, areas, base_deg, label_fn=None):
    """areas = parse_areas(scheme); label_fn(mask, w, h) -> (cx, cy) cells (the refresh's
    label_anchor) places each room's label on its v3 floor.
    -> {"version": 3, "floor": [...loops], "rooms": [{id, polys}], "doors": [...], "clutter": n}"""
    to_cell = lambda x, y: ((x - x_min) / res, (y - y_min) / res)          # noqa: E731
    seed_masks = {}
    for a in areas:
        rid = a["id"] - 9
        m = _fill_ring([to_cell(x, y) for x, y in a["outline"]], w, h)
        if sum(m) >= 10:
            seed_masks[rid] = m
    seeds = [i for m in seed_masks.values() for i in range(w * h) if m[i]]
    dev_doors = []
    for a in areas:
        dev_doors.extend(snap_door(d, base_deg) for d in (a.get("doors") or []))
    punch = set()
    for (ax, ay), (bx, by) in dev_doors:
        L = math.hypot(bx - ax, by - ay)
        if not (0.2 <= L <= 2.0):
            continue
        ux, uy = (bx - ax) / L, (by - ay) / L
        steps = int(L / (res / 2)) + 1
        for k in range(steps + 1):
            t = k * L / steps
            for o in range(-4, 5):
                off = o * DOOR_PUNCH_M / 4
                gx, gy = to_cell(ax + ux * t - uy * off, ay + uy * t + ux * off)
                ix, iy = int(gx), int(gy)
                if 0 <= ix < w and 0 <= iy < h:
                    punch.add(iy * w + ix)
    floor, clutter = floor_mask(cells, w, h, seeds, res, punch)
    openings = measure_doors(dev_doors, floor, [0] * (w * h), w, h, x_min, y_min, res)
    cut = _door_cuts([(d["a"], d["b"]) for d in openings], w, h, x_min, y_min, res)
    owner = room_partition(floor, w, h, seed_masks, cut)
    floor = bytearray(1 if (floor[i] and owner[i]) else 0 for i in range(w * h))
    floor_loops = vectorise_mask(floor, w, h, x_min, y_min, res, base_deg)
    padded = _pad_owner(owner, w, h, ROOM_PAD_CELLS)
    rooms = []
    for rid in sorted(seed_masks):
        m = bytearray(1 if padded[i] == rid else 0 for i in range(w * h))
        polys = vectorise_mask(m, w, h, x_min, y_min, res, base_deg, min_area_m2=0.05)
        fm = bytearray(1 if owner[i] == rid else 0 for i in range(w * h))
        n = sum(fm)
        if not n or not polys:
            continue
        # the room's own outline on the floor (selection ring; the fill polys reach into the walls)
        ring = vectorise_mask(fm, w, h, x_min, y_min, res, base_deg, min_area_m2=0.05)
        r = {"id": rid, "polys": polys, "ring": ring, "area_m2": round(n * res * res, 1)}
        anc = label_fn(fm, w, h) if label_fn else None
        if anc:
            r["label_m"] = [round(x_min + anc[0] * res, 3), round(y_min + anc[1] * res, 3)]
        rooms.append(r)
    doors = measure_doors(dev_doors, floor, owner, w, h, x_min, y_min, res)
    # outer shell = the biggest CCW loop (exterior walls; the card can draw them heavier)
    outer = max(range(len(floor_loops)), key=lambda k: _area(floor_loops[k])) if floor_loops else -1
    return {"version": 3, "floor": floor_loops, "outer": outer, "rooms": rooms, "doors": doors,
            "clutter_filled": len(clutter), "wall_axis_deg": round(base_deg, 2),
            "_floor_mask": floor, "_owner": owner}
