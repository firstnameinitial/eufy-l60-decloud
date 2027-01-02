// Home Assistant Lovelace map card for the de-clouded Eufy RoboVac L60.
// Reads map, live trail, and no-go JSON from /local/l60/ and publishes MQTT l60/cmd/*.
// Coordinates are millimetres in the vacuum map frame (y up); the bridge takes metres.
const FILES = "/local/l60/";
const E = { state: "sensor.robovac_l60_l60_state", battery: "sensor.robovac_l60_l60_battery", fan: "sensor.robovac_l60_l60_fan", boost: "sensor.robovac_l60_l60_boostiq",
  error: "sensor.robovac_l60_l60_error", failsafe: "sensor.robovac_l60_l60_dock_failsafe", link: "binary_sensor.robovac_l60_l60_link" };
const TABLE = "input_text.l60_preset_zone"; // optional x0,y0,x1,y1 in mm
const CELL = 3; // image pixels per 50 mm map cell
const FANS = ["Quiet", "Standard", "Turbo", "Max"];
const ERRORS = {
  LOW_WORK_BATTERY: "The battery is too low to keep cleaning", WHEEL_STUCK: "A wheel is stuck. Remove whatever is caught in it",
  WHEEL_SUSPENDED: "A wheel is off the ground. Put it on a flat floor", ROBOT_TRAPPED: "It is stuck. Clear the space around it", TRAPPED: "It is stuck. Clear the space around it",
  BUMPER_STUCK: "The bumper is stuck. Tap it a few times to free it", SIDE_BRUSH_STUCK: "The side brush is jammed. Remove hair and threads",
  ROLLER_BRUSH_STUCK: "The main brush is jammed. Remove hair and threads", CLIFF_SENSOR: "The drop sensors are dirty, or it is at an edge",
  LIDAR_BLOCKED: "The laser turret on top is blocked. Clear it", DUSTBIN_MISSING: "The dustbin is missing. Put it back in",
  FAN_STUCK: "The suction fan is stuck", DOCK_NOT_FOUND: "It cannot find the dock", START_IN_VIRTUAL_AREA: "It is standing in a no-go zone. Move it out",
};
const sleep = ms => new Promise(r => setTimeout(r, ms));
const getJson = f => fetch(`${FILES}${f}?_=${Date.now()}`, { cache: "no-store" }).then(r => { if (!r.ok) throw new Error(`${f}: ${r.status}`); return r.json(); });
const m3 = v => Math.round(v) / 1000; // mm to metres
const plain = n => String(n || "");
// Room fill palette (blue reserved for selection and active trail)
const FILL = ["#eeb076", "#9fd0ee", "#b58acb", "#f2d675", "#84ccab", "#df958d"], WALL = "#5d6d7e";
const ZONE = { always: ["#dc2626", "rgba(220,38,38,0.25)"], away: ["#d97706", "rgba(217,119,6,0.18)"], off: ["#64748b", "rgba(100,116,139,0.08)"] };
const HIT = "rgba(51,65,85,0.5)"; // furniture marks
const ICONS = {
  play: "M8 5v14l11-7z",
  pause: "M6 5h4v14H6zm8 0h4v14h-4z",
  dock: "M10 20v-6h4v6h5v-8h3L12 3 2 12h3v8z",
  locate: "M12 8a4 4 0 100 8 4 4 0 000-8zm8.94 3A8.994 8.994 0 0013 3.06V1h-2v2.06A8.994 8.994 0 003.06 11H1v2h2.06A8.994 8.994 0 0011 20.94V23h2v-2.06A8.994 8.994 0 0020.94 13H23v-2h-2.06zM12 19a7 7 0 110-14 7 7 0 010 14z",
  pin: "M12 2C8.13 2 5 5.13 5 9c0 5.25 7 13 7 13s7-7.75 7-13c0-3.87-3.13-7-7-7zm0 9.5a2.5 2.5 0 110-5 2.5 2.5 0 010 5z",
  rooms: "M3 3h8v8H3V3zm10 0h8v8h-8V3zM3 13h8v8H3v-8zm10 0h8v8h-8v-8z",
  edit: "M3 17.25V21h3.75L17.81 9.94l-3.75-3.75L3 17.25zM20.71 7.04a1 1 0 000-1.41l-2.34-2.34a1 1 0 00-1.41 0l-1.83 1.83 3.75 3.75 1.83-1.83z",
};

ICONS.cut = "M9.6 7.2A3.5 3.5 0 106.5 9.9L9 12l-2.5 2.1a3.5 3.5 0 103.1 2.7L12 14.6 18 20h3v-1L9.6 8.6zM6 8a1.5 1.5 0 110-3 1.5 1.5 0 010 3zm0 11a1.5 1.5 0 110-3 1.5 1.5 0 010 3zM21 4h-3l-4.7 4.6 1.5 1.3L21 5z";
ICONS.merge = "M3 5h7v4H5v6h5v4H3V5zm18 0h-7v4h5v6h-5v4h7V5zM8 11h8v2H8z";
ICONS.save = "M9 16.2l-3.5-3.5L4 14.2 9 19 20 8l-1.5-1.5z";
ICONS.spot = "M3 3h6v2H5v4H3V3zm12 0h6v6h-2V5h-4V3zM3 15h2v4h4v2H3v-6zm16 0h2v6h-6v-2h4v-4zM12 8a4 4 0 100 8 4 4 0 000-8z";
ICONS.table = "M2 7h20v3h-2v9h-2v-9H6v9H4v-9H2V7z";
const svg = (name, size = 15) =>
  `<svg width="${size}" height="${size}" viewBox="0 0 24 24" fill="currentColor" aria-hidden="true"><path d="${ICONS[name] || ""}"/></svg>`;

class L60VacuumCard extends HTMLElement {
  constructor() {
    super();
    this.attachShadow({ mode: "open" });
    this._mode = "pin"; // pin | rooms | spot | edit
    this._selectedRooms = new Set();
    this._sel = []; // rooms selected in the editor
    this._cut = null; // { a, b, drag } in mm
    this._cutting = false;
    this._busy = null;
    this._map = null; // { ts, img, crop, aff, rooms, lab, centre, masks }
    this._nogo = null; // the bridge's stored no-go set
    this._trail = { path: [] };
    this._zoom = { z: 1, x: 0, y: 0 }; // z = factor, x/y = centre in mm
    this._ptrs = new Map();
    this._zs = null; // zones being edited: [{ id, x0, y0, x1, y1 }]
    this._zi = -1;
    this._zdrag = null;
    this._box = null; // spot clean: { x0, y0, x1, y1 } in mm
    this._gesture = false; // true once a touch became a pinch or drag: it must not count as a tap
    this._pend = {}; // settings just sent, shown until the vacuum reports them
  }

  connectedCallback() { this._timer = setInterval(() => this._tick(), 1000); this._last = {}; }
  disconnectedCallback() { clearInterval(this._timer); }
  setConfig(config) { this._config = config || {}; }
  getCardSize() { return 8; }

  set hass(hass) {
    this._hass = hass;
    if (!this._built) this._build();
    this._render();
  }

  _st(eid) { return this._hass?.states?.[eid]; }
  _val(eid) { const s = this._st(eid)?.state; return ["unknown", "unavailable", "", undefined].includes(s) ? null : s; }

  // offline | cleaning | paused | returning | docked | idle. The L60's own words for cleaning are
  // "global_mopping", "exploration" and so on; the bridge adds "paused" and "charging".
  _state() {
    const s = this._val(E.state), fs = this._st(E.failsafe)?.attributes || {};
    if (this._st(E.link)?.state !== "on" || !s) return "offline";
    if (/paus/i.test(s)) return "paused";
    if (/go_dock|return/i.test(s)) return "returning";
    if (/clean|sweep|work|mopping|exploration|spot/i.test(s)) return "cleaning";
    return fs.docked || /simple_dock|charg/i.test(s) ? "docked" : "idle";
  }
  _moving() { return ["cleaning", "returning"].includes(this._state()); }

  // ----- files written by the bridge ------------------------------------------
  _tick() {
    if (!this._hass || document.visibilityState === "hidden" || !this.offsetParent) return;
    const vs = this._state(), woke = vs !== this._lastVs, now = Date.now();
    this._lastVs = vs;
    const due = (k, ms) => { if (woke || now - (this._last[k] || 0) >= ms) { this._last[k] = now; return true; } return false; };
    if (due("trail", this._moving() ? 3000 : 60000)) getJson("vac_trail.json").then(t => { if (t && Array.isArray(t.path)) { this._trail = t; this._draw(); } }).catch(() => {});
    if (due("nogo", 30000)) this._loadNogo().catch(() => {});
    if (!this._busy && due("map", 60000)) this._loadMap().catch(() => this._toast("The floor plan did not load"));
  }

  async _loadNogo() { this._nogo = await getJson("vac_nogo.json"); this._render(); return this._nogo; }

  async _loadMap() {
    const j = await getJson("vacuum_map_v3.json");
    if (this._map?.ts === j.ts) return j;
    const px = CELL / j.resolution_m; // image pixels per metre; the top row is y_max
    const aff = {
      v2m: (x, y) => ({ x: (x / 1000 - j.x_min) * px, y: (j.y_max - y / 1000) * px }),
      m2v: (x, y) => ({ x: Math.round((x / px + j.x_min) * 1000), y: Math.round((j.y_max - y / px) * 1000) }),
    };
    const entry = { ts: j.ts, id: j.map_id ?? 1, rooms: {}, aff, W: j.width, H: j.height, masks: {}, centre: {} };
    for (const r of j.rooms || []) {
      entry.rooms[r.id] = { id: String(r.id), name: r.name, polys: [r.polygon, ...(r.parts || [])].filter(p => Array.isArray(p) && p.length > 2 && Array.isArray(p[0])) };
      const c = aff.v2m(r.label_m[0] * 1000, r.label_m[1] * 1000);
      entry.centre[r.id] = { x: c.x / CELL, y: c.y / CELL };
    }
    entry.lab = this._label(entry);
    if (j.grid && await this._scan(entry, j).catch(e => (console.warn("l60 card: scan", e), false))) { /* drawn from the scan */ }
    else if (j.fp3?.floor?.length) {
      this._outline(entry, j.fp3);
    } else { // no clean outlines: fall back to the raw scan
      const img = new Image();
      img.src = `${FILES}vacuum_map.png?v=${j.ts}`;
      await img.decode();
      entry.crop = this._computeCrop(img);
      entry.img = this._clear(img);
    }
    this._map = entry;
    const ids = new Set(Object.keys(entry.rooms));
    for (const id of this._selectedRooms) if (!ids.has(id)) this._selectedRooms.delete(id);
    if (!this._busy) this._sel = this._sel.filter(id => ids.has(id));
    if (this._mode === "spot" && !this._box) this._newBox();
    this._render();
    return j;
  }

  // Which room each map cell belongs to, from the vacuum's own room outlines
  _label(e) {
    const lab = new Int32Array(e.W * e.H);
    for (const r of Object.values(e.rooms)) for (const poly of r.polys) {
      const p = poly.map(([x, y]) => { const m = e.aff.v2m(x * 1000, y * 1000); return [m.x / CELL, m.y / CELL]; });
      const ys = p.map(q => q[1]);
      for (let y = Math.max(0, Math.floor(Math.min(...ys))); y < Math.min(e.H, Math.max(...ys)); y++) {
        const cy = y + 0.5, xs = [];
        for (let i = 0, j = p.length - 1; i < p.length; j = i++) {
          const [ax, ay] = p[i], [bx, by] = p[j];
          if ((ay > cy) !== (by > cy)) xs.push(ax + (cy - ay) * (bx - ax) / (by - ay));
        }
        xs.sort((a, b) => a - b);
        for (let i = 0; i + 1 < xs.length; i += 2) for (let x = Math.max(0, Math.ceil(xs[i] - 0.5)); x + 0.5 < xs[i + 1] && x < e.W; x++) lab[y * e.W + x] = +r.id;
      }
    }
    return lab;
  }

  // Clean straight walls from the bridge's outline, plus the furniture the laser saw (chair legs, sofa edges)
  // as light marks. Thin spikes in the outline inside one room are furniture, not walls.
  async _scan(e, j) {
    const z = Uint8Array.from(atob(j.grid), c => c.charCodeAt(0));
    const raw = new Int8Array(await new Response(new Blob([z]).stream().pipeThrough(new DecompressionStream("deflate"))).arrayBuffer());
    const { W, H } = e, N = W * H;
    if (raw.length !== N || !j.fp3?.floor?.length) return false;
    const v = new Int8Array(N); // top row = y_max, as everywhere else in the card
    for (let y = 0; y < H; y++) v.set(raw.subarray((H - 1 - y) * W, (H - y) * W), y * W);
    const near = i => { const x = i % W, o = []; if (x) o.push(i - 1); if (x < W - 1) o.push(i + 1); if (i >= W) o.push(i - W); if (i < N - W) o.push(i + W); return o; };
    // Each free cell belongs to a room: the vacuum's own outline first, then whatever is reached from it within 60 cm
    const own = new Int32Array(N), lab = this._label(e);
    let edge = [];
    for (let i = 0; i < N; i++) if (lab[i] && v[i] > 0) { own[i] = lab[i]; edge.push(i); }
    if (!edge.length) return false;
    const spread = (steps, ok) => { for (let s = 0; s < steps && edge.length; s++) { const next = []; for (const i of edge) for (const n of near(i)) if (!own[n] && ok(n)) { own[n] = own[i]; next.push(n); } edge = next; } };
    spread(12, n => v[n] > 0);
    const floor = own;
    const roomAt = ([x, y]) => { const m = e.aff.v2m(x * 1000, y * 1000), cx = Math.floor(m.x / CELL), cy = Math.floor(m.y / CELL), s = new Set();
      for (let a = -3; a <= 3; a++) for (let c = -3; c <= 3; c++) { const i = (cy + a) * W + cx + c; if (floor[i]) s.add(floor[i]); } return s; };
    this._outline(e, { ...j.fp3, floor: this._walls(j.fp3.floor, roomAt) });
    // Room colour: from the vacuum's own rooms outwards to the walls, past furniture but never through a wall
    const g = document.createElement("canvas").getContext("2d"), open = new Uint8Array(N), room = new Int32Array(N);
    g.lineWidth = 1.5 * CELL;
    for (let i = 0; i < N; i++) { const x = (i % W + 0.5) * CELL, y = (((i / W) | 0) + 0.5) * CELL; open[i] = g.isPointInPath(e.floor, x, y, "evenodd") && !g.isPointInStroke(e.floor, x, y) ? 1 : 0; }
    // door lines are hard borders: colour never steps across one (extended a cell past each jamb)
    const cuts = e.doors.map(([a, b]) => { const L = Math.hypot(b.x - a.x, b.y - a.y) || 1, ux = (b.x - a.x) / L, uy = (b.y - a.y) / L, x = 1.5 * CELL;
      return { a: { x: a.x - ux * x, y: a.y - uy * x }, b: { x: b.x + ux * x, y: b.y + uy * x } }; });
    const cen = i => [(i % W + 0.5) * CELL, (((i / W) | 0) + 0.5) * CELL];
    const side = (p, q, r) => (q.x - p.x) * (r[1] - p.y) - (q.y - p.y) * (r[0] - p.x);
    const crosses = (i, n) => { const P = cen(i), Q = cen(n); for (const { a, b } of cuts) {
      if (Math.max(P[0], Q[0]) < Math.min(a.x, b.x) - 1 || Math.min(P[0], Q[0]) > Math.max(a.x, b.x) + 1 || Math.max(P[1], Q[1]) < Math.min(a.y, b.y) - 1 || Math.min(P[1], Q[1]) > Math.max(a.y, b.y) + 1) continue;
      const d1 = side(a, b, P), d2 = side(a, b, Q); if ((d1 > 0) === (d2 > 0)) continue;
      const A = [a.x, a.y], B = [b.x, b.y], p = { x: P[0], y: P[1] }, q = { x: Q[0], y: Q[1] };
      if ((side(p, q, A) > 0) !== (side(p, q, B) > 0)) return true; } return false; };
    const grow = (steps, ok) => { let q = []; for (let i = 0; i < N; i++) if (room[i]) q.push(i); for (let s = 0; s < steps && q.length; s++) { const t = []; for (const i of q) for (const n of near(i)) if (!room[n] && ok(n) && !crosses(i, n)) { room[n] = room[i]; t.push(n); } q = t; } };
    // a scrap of one room cut off by a wall from the rest of it is not that room
    const seenRoom = new Uint8Array(N), parts = {};
    for (let i = 0; i < N; i++) if (lab[i] && open[i] && !seenRoom[i]) {
      const c = [i]; seenRoom[i] = 1;
      for (let q = 0; q < c.length; q++) for (const n of near(c[q])) if (lab[n] === lab[i] && open[n] && !seenRoom[n] && !crosses(c[q], n)) { seenRoom[n] = 1; c.push(n); }
      (parts[lab[i]] ||= []).push(c);
    }
    // keep each room's biggest part, and any other part of 0.1 m2 or more on its side of the doors
    // (an inward-open door leaf scans as a wall and splits the room; that corner is still the room)
    for (const id in parts) { const ps = parts[id].sort((x, y) => y.length - x.length); ps.forEach((c, k) => { if (!k || c.length >= 40) for (const n of c) room[n] = +id; }); }
    grow(60, n => open[n]); grow(4, () => true);
    const under = room;
    e.under = {};
    for (const id of Object.keys(e.rooms)) {
      const a = new Float32Array(N);
      for (let i = 0; i < N; i++) a[i] = under[i] === +id ? 1 : 0;
      e.under[id] = this._trace(this._soft(a, W, H), W, H, 0.5);
    }
    // Furniture: what the laser hit inside the rooms, away from the walls
    const inside = new Uint8Array(N);
    for (let i = 0; i < N; i++) if (v[i] < -12) { // weaker than that is noise
      const x = (i % W + 0.5) * CELL, y = (((i / W) | 0) + 0.5) * CELL;
      if (!g.isPointInPath(e.floor, x, y, "evenodd")) continue;
      g.lineWidth = 5 * CELL; inside[i] = g.isPointInStroke(e.floor, x, y) ? 1 : 2; // 1 = belongs to the wall
    }
    const hit = new Float32Array(N).fill(-0.5), seen = new Uint8Array(N);
    for (let i = 0; i < N; i++) if (inside[i] === 2 && !seen[i]) {
      const c = [i]; let wall = false; seen[i] = 1;
      for (let q = 0; q < c.length; q++) for (const d of [-W - 1, -W, -W + 1, -1, 1, W - 1, W, W + 1]) { const n = c[q] + d; if (inside[n] === 1) wall = true; else if (inside[n] === 2 && !seen[n]) { seen[n] = 1; c.push(n); } }
      if (!wall || c.length > 5) for (const n of c) hit[n] = -v[n] / 127;
    }
    e.hits = this._trace(hit, W, H, 0);
    return true;
  }
  // Cut spikes off the floor outline: a narrow mouth, little area, and the same single room all round it
  _walls(loops, roomAt) {
    const area = l => l.reduce((s, [x, y], i) => { const [a, b] = l[(i + 1) % l.length]; return s + x * b - a * y; }, 0) / 2;
    const one = pts => { const s = new Set(); for (const p of pts) for (const r of roomAt(p)) s.add(r); return s.size === 1; };
    const out = [];
    loops.forEach((l, n) => {
      if (n && Math.abs(area(l)) < 1.5 && one(l)) return; // an island in one room is furniture
      if (!n) for (let again = true; again;) {
        again = false;
        const A = area(l), N = l.length; let best = null;
        for (let i = 0; i < N; i++) for (let m = 2; m <= 14 && m < N - 3; m++) {
          const a = l[i], b = l[(i + m) % N], mouth = Math.hypot(a[0] - b[0], a[1] - b[1]);
          if (mouth > 0.45) continue;
          const cut = Array.from({ length: m + 1 }, (_, k) => l[(i + k) % N]), gain = Math.sign(A) * -area(cut);
          const deep = Math.max(...cut.map(p => Math.hypot(p[0] - a[0], p[1] - a[1])));
          if (gain > 0.004 && gain < 0.5 && deep > 0.15 && deep > mouth * 0.8 && one(cut) && (!best || gain > best.gain)) best = { i, m, gain };
        }
        if (best) { const { i, m } = best; l = Array.from({ length: N - m + 1 }, (_, k) => l[(i + m + k) % N]); again = true; }
      }
      // a wall never ends in a needle point: blunt it back to where it has some thickness
      if (!n) { const s = Math.sign(area(l)); l = l.map((p, i) => {
        const a = l[(i + l.length - 1) % l.length], b = l[(i + 1) % l.length], u = [a[0] - p[0], a[1] - p[1]], w = [b[0] - p[0], b[1] - p[1]], U = Math.hypot(...u), V = Math.hypot(...w);
        const dot = (u[0] * w[0] + u[1] * w[1]) / (U * V), turn = (p[0] - a[0]) * (b[1] - p[1]) - (p[1] - a[1]) * (b[0] - p[0]);
        if (dot < 0.82 || turn * s > 0 || Math.min(U, V) < 0.12 || !one([p])) return p;
        const [d, D, k] = U > V ? [u, U, V] : [w, V, U]; return [p[0] + d[0] / D * k * dot, p[1] + d[1] / D * k * dot];
      }); }
      out.push(l);
    });
    return out;
  }
  _soft(f, W, H) {
    const o = new Float32Array(W * H);
    for (let y = 1; y < H - 1; y++) for (let x = 1; x < W - 1; x++) { const i = y * W + x; o[i] = (4 * f[i] + 2 * (f[i - 1] + f[i + 1] + f[i - W] + f[i + W]) + f[i - W - 1] + f[i - W + 1] + f[i + W - 1] + f[i + W + 1]) / 16; }
    return o;
  }
  // Outline of everything above t (marching squares with interpolation), as a path in image pixels
  _trace(f, W, H, t) {
    const next = new Map(), pt = new Map();
    const cut = (a, b) => { // point where the line between two cell centres crosses t
      const lo = Math.min(a, b), key = lo * 2 + (Math.abs(a - b) === 1 ? 0 : 1);
      if (!pt.has(key)) { const k = (t - f[a]) / (f[b] - f[a]), ax = a % W, ay = (a / W) | 0, bx = b % W, by = (b / W) | 0; pt.set(key, [(ax + 0.5 + k * (bx - ax)) * CELL, (ay + 0.5 + k * (by - ay)) * CELL]); }
      return key;
    };
    for (let y = 0; y < H - 1; y++) for (let x = 0; x < W - 1; x++) {
      const c = [y * W + x, y * W + x + 1, (y + 1) * W + x + 1, (y + 1) * W + x], on = c.map(i => f[i] > t), n = on.filter(Boolean).length;
      if (!n || n === 4) continue;
      // walking round the square: leaves the shape at "out", comes back in at "back"
      const out = [], back = [];
      for (let k = 0; k < 4; k++) { const m = (k + 1) % 4; if (on[k] && !on[m]) out.push(cut(c[k], c[m])); else if (!on[k] && on[m]) back.push([k, cut(c[k], c[m])]); }
      if (out.length === 1) next.set(out[0], back[0][1]);
      else { const o0 = on[0] ? 0 : 1; // two opposite corners: keep them apart
        for (const k of [o0, o0 + 2]) next.set(cut(c[k], c[(k + 1) % 4]), cut(c[(k + 3) % 4], c[k])); }
    }
    const p = new Path2D();
    while (next.size) {
      const start = next.keys().next().value; let k = start, first = true;
      while (next.has(k)) { const q = pt.get(k); first ? p.moveTo(...q) : p.lineTo(...q); first = false; const n = next.get(k); next.delete(k); k = n; }
      p.closePath();
    }
    return p;
  }

  // The bridge's clean floor outline, room shapes and doors as drawing paths, in image pixels
  _outline(e, fp) {
    const path = loops => {
      const p = new Path2D();
      for (const l of loops) if (l?.length > 2) { l.forEach(([x, y], i) => { const m = e.aff.v2m(x * 1000, y * 1000); i ? p.lineTo(m.x, m.y) : p.moveTo(m.x, m.y); }); p.closePath(); }
      return p;
    };
    e.floor = path(fp.floor);
    e.shape = {};
    for (const r of fp.rooms || []) {
      e.shape[r.id] = path(r.polys || []);
      if (r.label_m && e.centre[r.id]) { const c = e.aff.v2m(r.label_m[0] * 1000, r.label_m[1] * 1000); e.centre[r.id] = { x: c.x / CELL, y: c.y / CELL }; }
    }
    e.doors = (fp.doors || []).filter(d => d.a && d.b).map(d => [d.a, d.b].map(([x, y]) => e.aff.v2m(x * 1000, y * 1000)));
    const pts = fp.floor.flat().map(([x, y]) => e.aff.v2m(x * 1000, y * 1000)), xs = pts.map(p => p.x), ys = pts.map(p => p.y), pad = 10;
    e.crop = { x: Math.min(...xs) - pad, y: Math.min(...ys) - pad, w: Math.max(...xs) - Math.min(...xs) + 2 * pad, h: Math.max(...ys) - Math.min(...ys) + 2 * pad };
  }

  // Drawn as shapes, not as a picture, so it stays sharp at every zoom and screen size
  _plan(ctx, L, e, picked) {
    ctx.save();
    ctx.translate(L.ox - L.c.x * L.scale, L.oy - L.c.y * L.scale);
    ctx.scale(L.scale, L.scale);
    ctx.lineJoin = "round";
    ctx.strokeStyle = WALL; ctx.lineWidth = 7; ctx.stroke(e.floor); // the fills cover the inner half
    ctx.clip(e.floor, "evenodd");
    ctx.fillStyle = FILL[0]; ctx.fill(e.floor, "evenodd");
    ctx.lineWidth = 40; // bleed each colour outwards first, so floor no room claims takes its neighbour's
    for (const id of Object.keys(e.shape).reverse()) { ctx.strokeStyle = FILL[(id - 1) % FILL.length]; ctx.stroke(e.shape[id]); }
    for (const id in e.under || {}) { ctx.fillStyle = FILL[(id - 1) % FILL.length]; ctx.fill(e.under[id], "evenodd"); }
    if (!e.under) for (const id in e.shape) { ctx.fillStyle = FILL[(id - 1) % FILL.length]; ctx.fill(e.shape[id]); }
    if (e.hits) { ctx.fillStyle = HIT; ctx.fill(e.hits, "evenodd"); }
    for (const id of picked) if (e.shape[id]) { ctx.fillStyle = "rgba(29,78,216,0.66)"; ctx.fill(e.shape[id]); }
    ctx.lineWidth = 2; ctx.strokeStyle = "rgba(255,255,255,0.75)"; ctx.setLineDash([5, 4]);
    for (const [a, b] of e.doors) { ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke(); }
    ctx.restore();
  }

  // The floor plan has a white background; make it see-through so the card also works in a dark theme.
  _clear(img) {
    const c = document.createElement("canvas");
    c.width = img.naturalWidth; c.height = img.naturalHeight;
    const g = c.getContext("2d");
    g.drawImage(img, 0, 0);
    const d = g.getImageData(0, 0, c.width, c.height);
    for (let i = 0; i < d.data.length; i += 4) if (d.data[i] > 250 && d.data[i + 1] > 250 && d.data[i + 2] > 250) d.data[i + 3] = 0;
    g.putImageData(d, 0, 0);
    return c;
  }

  _roomName(id) { return plain(this._map?.rooms[id]?.name) || `Room ${id}`; }

  // ----- commands -------------------------------------------------------------
  _cmd(action, payload = "1") {
    return this._hass.callService("mqtt", "publish", { topic: `l60/cmd/${action}`, payload: typeof payload === "string" ? payload : JSON.stringify(payload) });
  }
  // The bridge drops a command it cannot deliver, so say so here instead of claiming success.
  _send(action, payload, msg) {
    const no = this._unreachable();
    if (no) { this._toast(no); return; }
    this._cmd(action, payload).then(() => msg && this._toast(msg), e => this._toast(`Not sent: ${e?.message || e}`));
  }
  _unreachable() {
    if (this._state() === "offline") return "The vacuum is offline";
    return this._st(E.failsafe)?.state === "offline" ? "The vacuum is not taking commands" : null;
  }

  _cleanBox(b, msg) {
    if (!["docked", "idle", "paused"].includes(this._state())) { this._toast(this._unreachable() || "It is busy. Pause or dock it first"); return; }
    this._send("zone_clean", { x: m3((b.x0 + b.x1) / 2), y: m3((b.y0 + b.y1) / 2), w: m3(Math.abs(b.x1 - b.x0)), h: m3(Math.abs(b.y1 - b.y0)), times: 1, map_id: this._map.id }, msg);
  }

  _set(key, action, v, msg) {
    this._pend[key] = { v, t: Date.now() };
    this._render();
    this._send(action, v, msg);
  }
  _shown(key, eid) {
    const v = this._val(eid), p = this._pend[key];
    if (p && (p.v === v || Date.now() - p.t > 15000)) delete this._pend[key];
    return this._pend[key]?.v ?? v;
  }

  // ----- no-go zones ----------------------------------------------------------
  // Two kinds in one list. Permanent zones always count. Trouble spots (found in the cleaning records,
  // or marked by hand) count only while nobody is home, and can be switched off.
  _stored() {
    const box = z => { const x = z.quad.map(p => p[0] * 1000), y = z.quad.map(p => p[1] * 1000); return { x0: Math.min(...x), y0: Math.min(...y), x1: Math.max(...x), y1: Math.max(...y) }; };
    return [...(this._nogo?.away_zones || []).map(z => ({ key: z.hid, spot: true, when: z.on ? "away" : "off", label: plain(z.label), n: z.count, ...box(z) })),
      ...(this._nogo?.zones || []).map(z => ({ key: z.id, when: "always", label: z.label, ...box(z) }))];
  }
  _zones() { return this._mode === "edit" && this._zs ? this._zs : this._stored(); }
  // Boxes overlap: take the smallest one under the finger
  _zoneAt(v) {
    let best = -1, size = Infinity;
    this._zones().forEach((z, i) => {
      const w = Math.abs(z.x1 - z.x0), h = Math.abs(z.y1 - z.y0);
      if (v.x >= Math.min(z.x0, z.x1) && v.x <= Math.max(z.x0, z.x1) && v.y >= Math.min(z.y0, z.y1) && v.y <= Math.max(z.y0, z.y1) && w * h < size) { best = i; size = w * h; }
    });
    return best;
  }
  _addZone() {
    const e = this._map;
    if (!e || !this._nogo) return;
    const L = this._drawLayout(this.shadowRoot.getElementById("cv"), e), k = L.scale * CELL / 50;
    const c = e.aff.m2v(L.c.x + (L.cw / 2 - L.ox) / L.scale, L.c.y + (L.ch / 2 - L.oy) / L.scale), r = Math.max(250, Math.min(1000, 45 / k));
    this._zs ||= this._stored();
    this._zs.push({ when: "always", x0: c.x - r, y0: c.y - r, x1: c.x + r, y1: c.y + r });
    this._zi = this._zs.length - 1;
    this._sel = [];
    this._render();
  }
  _saveZones() {
    const norm = z => ({ ...z, x0: Math.min(z.x0, z.x1), x1: Math.max(z.x0, z.x1), y0: Math.min(z.y0, z.y1), y1: Math.max(z.y0, z.y1) });
    const want = this._zs.map(norm), moved = (a, b) => ["x0", "y0", "x1", "y1"].some(k => Math.abs(a[k] - b[k]) > 2);
    const quad = z => [[z.x0, z.y0], [z.x1, z.y0], [z.x1, z.y1], [z.x0, z.y1]].map(p => p.map(m3));
    this._run("Saving zones…", async () => {
      await this._loadNogo();
      const have = this._stored(), drop = h => this._cmd(h.spot ? "hotspot_remove" : "nogo_remove", { id: h.key });
      for (const z of want) {
        const h = have.find(q => q.key === z.key);
        if (h && h.when === z.when && !moved(h, z)) continue;
        if (h?.spot && z.when !== "always") {
          if (moved(h, z)) await this._cmd("hotspot_quad", { id: z.key, quad: quad(z) });
          if (h.when !== z.when) await this._cmd("hotspot_avoid", { id: z.key, on: z.when === "away" });
          continue;
        }
        // New, changed kind, or a moved permanent zone (the bridge cannot move those): add first, then drop the old one
        if (z.when === "always") await this._cmd("nogo_add", { quad: quad(z), label: z.label || "drawn", src: "manual" });
        else await this._cmd("hotspot_add", { x: m3((z.x0 + z.x1) / 2), y: m3((z.y0 + z.y1) / 2), quad: quad(z), label: z.label && z.label !== "drawn" ? z.label : "Drawn", avoid: z.when === "away" });
        await sleep(300); // the bridge names zones by the clock
        if (h) await drop(h);
      }
      for (const h of have) if (!want.some(z => z.key === h.key)) await drop(h);
      const done = () => { const now = this._stored(); return !this._nogo.pending && now.length === want.length && want.every(z => now.some(n => n.when === z.when && !moved(n, z))); };
      let ok = false;
      for (let i = 0; i < 25 && !ok; i++) { await sleep(1000); await this._loadNogo(); ok = done(); }
      this._zs = null; this._zi = -1;
      if (!ok) throw new Error(this._nogo.pending ? "the vacuum has not confirmed yet. The zones are stored and will be sent when it answers" : "not every change was taken. Check the zones on the map");
      return "Zones saved";
    });
  }

  // ----- room editor ----------------------------------------------------------
  async _run(label, fn) {
    if (this._busy) return;
    const no = this._unreachable() || (["docked", "idle"].includes(this._state()) ? null : "It must be docked or idle to edit the map");
    if (no) { this._toast(no); return; }
    this._busy = label;
    this._render();
    let msg;
    try { msg = await fn(); } catch (e) { msg = `Failed: ${e?.message || e}`; }
    this._busy = null;
    this._sel = []; this._cutting = false; this._cut = null;
    this._render();
    this._toast(msg || "Saved");
  }

  // Send an edit, then wait until the bridge has redrawn the map from the vacuum's new room table.
  async _edit(spec) {
    const req = `${Date.now()}`;
    await this._cmd("map_edit", { ...spec, map_id: this._map.id, execute: true, req });
    for (const t0 = Date.now(); Date.now() - t0 < 150000;) {
      await sleep(2500);
      const j = await getJson("vacuum_map.json").catch(() => null);
      if (String(j?.edit_ref) === req) { await this._loadMap(); return j.edit_applied !== false; }
    }
    throw new Error("the vacuum has not sent a new map yet. Look again in a few minutes");
  }

  // An edit renumbers rooms and can drop names. The same outline is the same room: put its name back.
  async _geometry(spec, names) {
    const box = r => { const p = r.polys.flat(); return [Math.min(...p.map(q => q[0])), Math.min(...p.map(q => q[1])), Math.max(...p.map(q => q[0])), Math.max(...p.map(q => q[1]))]; };
    const before = Object.values(this._map.rooms).filter(r => r.polys.length).map(r => ({ name: r.name, box: box(r) }));
    if (!(await this._edit(spec))) return false;
    const fix = [], fresh = [];
    for (const r of Object.values(this._map.rooms)) {
      if (!r.polys.length) continue;
      const b = box(r), o = before.find(q => q.box.every((v, i) => Math.abs(v - b[i]) <= 0.1));
      if (!o) fresh.push({ r, size: (b[2] - b[0]) * (b[3] - b[1]) });
      else if (o.name && o.name !== r.name) fix.push([r.id, o.name]);
    }
    fresh.sort((p, q) => q.size - p.size);
    if (fresh[0] && names && fresh[0].r.name !== names) fix.push([fresh[0].r.id, names]);
    for (const [room, name] of fix) await this._edit({ op: "rename", room: Number(room), name });
    return true;
  }

  _saveRoom() {
    const id = this._sel[0], old = this._map.rooms[id].name, typed = this.shadowRoot.getElementById("rname").value.trim();
    const name = typed;
    if (!typed || name === old) { this._sel = []; this._render(); return; }
    this._run("Saving the name…", async () => (await this._edit({ op: "rename", room: Number(id), name })) ? `Saved ${plain(name)}` : "The vacuum refused that name");
  }
  _merge() {
    const [a, b] = this._sel, keep = this._map.rooms[a].name || this._map.rooms[b].name;
    this._run("Merging rooms…", async () => (await this._geometry({ op: "merge", rooms: [Number(a), Number(b)] }, keep)) ? "Rooms merged" : "The vacuum refused: only rooms that touch can be merged");
  }
  _split() {
    const id = this._sel[0], l = this._cutLine();
    if (!l) return;
    const points = [[m3(l.a.x), m3(l.a.y)], [m3(l.b.x), m3(l.b.y)]];
    this._run("Splitting room…", async () => (await this._geometry({ op: "divide", room: Number(id), points }, this._map.rooms[id].name)) ? "Room split. Now name the new part" : "The vacuum refused that cut: draw it right across the room");
  }
  _selectRoom(id) {
    const i = this._sel.indexOf(id);
    if (i >= 0) this._sel.splice(i, 1);
    else { this._sel.push(id); if (this._sel.length > 2) this._sel.shift(); }
    if (this._sel.length === 1) this.shadowRoot.getElementById("rname").value = this._roomName(this._sel[0]);
    this._render();
  }

  _mask(entry, id, color) {
    const key = id + color;
    if (entry.masks[key]) return entry.masks[key];
    const m = document.createElement("canvas");
    m.width = entry.W; m.height = entry.H;
    const g = m.getContext("2d");
    g.fillStyle = color;
    for (let k = 0; k < entry.lab.length; k++) if (entry.lab[k] === +id) g.fillRect(k % entry.W, (k / entry.W) | 0, 1, 1);
    return (entry.masks[key] = m);
  }

  _roomAt(entry, v) {
    const m = entry.aff.v2m(v.x, v.y), cx = Math.floor(m.x / CELL), cy = Math.floor(m.y / CELL);
    for (let r = 0; r <= 4; r++) for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
      if (Math.max(Math.abs(dx), Math.abs(dy)) !== r) continue;
      const x = cx + dx, y = cy + dy;
      if (x < 0 || y < 0 || x >= entry.W || y >= entry.H) continue;
      const id = entry.lab[y * entry.W + x];
      if (id) return String(id);
    }
    return null;
  }

  _handles(z) {
    return [["x0", "y0"], ["x1", "y1"], ["x1", "y0"], ["x0", "y1"]];
  }

  _zoneDown(e) {
    if (this._mode === "spot" && this._box && !this._busy) {
      const v = this._eventXY(e), z = this._box;
      if (!v) return false;
      const h = this._handles(z).find(([a, b]) => Math.hypot(z[a] - v.x, z[b] - v.y) * v.pxPerMm < 22);
      const inside = v.x >= Math.min(z.x0, z.x1) && v.x <= Math.max(z.x0, z.x1) && v.y >= Math.min(z.y0, z.y1) && v.y <= Math.max(z.y0, z.y1);
      if (!h && !inside) return false;
      this._zdrag = { h, v, z: { ...z } };
      return true;
    }
    if (this._mode !== "edit" || this._zi < 0 || this._busy || this._cutting) return false;
    const v = this._eventXY(e), z = this._zones()[this._zi];
    if (!v || !z) return false;
    const h = this._handles(z).find(([a, b]) => Math.hypot(z[a] - v.x, z[b] - v.y) * v.pxPerMm < 22);
    if (!h && this._zoneAt(v) !== this._zi) return false;
    if (!this._zs) this._zs = this._zones().map(q => ({ ...q }));
    this._zdrag = { h, v, z: { ...this._zs[this._zi] } };
    return true;
  }

  _putZone(z) { if (this._mode === "spot") this._box = z; else this._zs[this._zi] = z; }

  _zoneMove(e) {
    const d = this._zdrag, v = this._eventXY(e);
    if (!d || !v) return;
    const z = { ...d.z }, dx = v.x - d.v.x, dy = v.y - d.v.y;
    if (d.h) { z[d.h[0]] += dx; z[d.h[1]] += dy; } else { z.x0 += dx; z.x1 += dx; z.y0 += dy; z.y1 += dy; }
    this._putZone(z);
    this._gesture = true;
    this._draw();
  }

  _newBox(at) {
    const entry = this._map, t = !at && this._tableArea();
    if (t) { this._box = t; return; }
    if (!entry?.aff) return;
    const L = this._drawLayout(this.shadowRoot.getElementById("cv"), entry);
    const c = at || entry.aff.m2v(L.c.x + (L.cw / 2 - L.ox) / L.scale, L.c.y + (L.ch / 2 - L.oy) / L.scale);
    const w = this._box ? Math.abs(this._box.x1 - this._box.x0) / 2 : 750, h = this._box ? Math.abs(this._box.y1 - this._box.y0) / 2 : 750;
    this._box = { x0: c.x - w, y0: c.y - h, x1: c.x + w, y1: c.y + h };
  }

  _boxText() {
    const b = this._box;
    return [Math.min(b.x0, b.x1), Math.min(b.y0, b.y1), Math.max(b.x0, b.x1), Math.max(b.y0, b.y1)].map(Math.round).join(",");
  }

  _boxSize() { return this._box ? [Math.abs(this._box.x1 - this._box.x0) / 1000, Math.abs(this._box.y1 - this._box.y0) / 1000] : [0, 0]; }

  _tableArea() {
    const p = (this._st(TABLE)?.state || "").split(",").map(Number);
    return p.length === 4 && p.every(Number.isFinite) ? { x0: p[0], y0: p[1], x1: p[2], y1: p[3] } : null;
  }

  _toast(msg) {
    const el = this.shadowRoot.getElementById("toast");
    el.textContent = msg;
    el.classList.add("show");
    clearTimeout(this._toastTimer);
    this._toastTimer = setTimeout(() => el.classList.remove("show"), 2600);
  }

  _computeCrop(img) {
    const off = document.createElement("canvas");
    off.width = img.naturalWidth;
    off.height = img.naturalHeight;
    const g = off.getContext("2d");
    g.drawImage(img, 0, 0);
    const d = g.getImageData(0, 0, off.width, off.height).data;
    let minX = off.width, minY = off.height, maxX = 0, maxY = 0;
    for (let y = 0; y < off.height; y += 4) {
      for (let x = 0; x < off.width; x += 4) {
        const i = (y * off.width + x) * 4;
        if (d[i + 3] > 20 && (d[i] < 245 || d[i + 1] < 245 || d[i + 2] < 245)) {
          if (x < minX) minX = x;
          if (x > maxX) maxX = x;
          if (y < minY) minY = y;
          if (y > maxY) maxY = y;
        }
      }
    }
    if (maxX <= minX || maxY <= minY) return { x: 0, y: 0, w: off.width, h: off.height };
    const pad = 16;
    minX = Math.max(0, minX - pad);
    minY = Math.max(0, minY - pad);
    maxX = Math.min(off.width, maxX + pad);
    maxY = Math.min(off.height, maxY + pad);
    return { x: minX, y: minY, w: maxX - minX, h: maxY - minY };
  }

  _drawLayout(cv, entry) {
    const rect = cv.parentElement.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const cw = Math.max(200, Math.floor(rect.width));
    const ch = Math.max(200, Math.floor(rect.height));
    if (cv.width !== Math.floor(cw * dpr) || cv.height !== Math.floor(ch * dpr)) {
      cv.width = Math.floor(cw * dpr);
      cv.height = Math.floor(ch * dpr);
    }
    const c = entry.crop || { x: 0, y: 0, w: entry.img.naturalWidth, h: entry.img.naturalHeight };
    const scale = Math.min((cw - 16) / c.w, (ch - 16) / c.h);
    const zm = this._zoom;
    if (zm.z > 1) {
      const s = scale * zm.z, m = this._clampCentre(entry.aff.v2m(zm.x, zm.y), c, cw, ch, s);
      return { dpr, cw, ch, c, scale: s, base: scale, dw: c.w * s, dh: c.h * s, ox: cw / 2 - (m.x - c.x) * s, oy: ch / 2 - (m.y - c.y) * s };
    }
    const dw = c.w * scale, dh = c.h * scale;
    const ox = (cw - dw) / 2, oy = (ch - dh) / 2;
    return { dpr, cw, ch, c, scale, base: scale, dw, dh, ox, oy };
  }

  _clampCentre(m, c, cw, ch, s) {
    const axis = (v, from, size, view) => {
      const half = view / 2 / s, pad = 24 / s;
      return size + 2 * pad <= 2 * half ? from + size / 2 : Math.min(Math.max(v, from + half - pad), from + size - half + pad);
    };
    return { x: axis(m.x, c.x, c.w, cw), y: axis(m.y, c.y, c.h, ch) };
  }

  _zoomBy(factor, px, py, dx = 0, dy = 0) {
    const entry = this._map;
    if (!entry?.aff) return;
    const L = this._drawLayout(this.shadowRoot.getElementById("cv"), entry);
    px ??= L.cw / 2; py ??= L.ch / 2;
    const z = Math.min(8, Math.max(1, (L.scale / L.base) * factor)), s = L.base * z;
    const mx = L.c.x + (px - dx - L.ox) / L.scale, my = L.c.y + (py - dy - L.oy) / L.scale;
    if (z < 1.02) this._zoom = { z: 1, x: 0, y: 0 };
    else {
      const m = this._clampCentre({ x: mx - (px - L.cw / 2) / s, y: my - (py - L.ch / 2) / s }, L.c, L.cw, L.ch, s);
      this._zoom = { z, ...entry.aff.m2v(m.x, m.y) };
    }
    this._zoomUi();
    this._draw();
  }

  _zoomUi() {
    const sr = this.shadowRoot, z = this._zoom.z;
    sr.getElementById("z-out").disabled = sr.getElementById("z-fit").disabled = z <= 1;
    sr.getElementById("z-in").disabled = z >= 8;
    // Unzoomed, one finger still scrolls the page; zoomed in, it moves the map.
    sr.getElementById("cv").style.touchAction = this._cutting || this._zi >= 0 || z > 1 ? "none" : "pan-y";
  }

  _bindZoom(cv) {
    const at = e => { const r = cv.getBoundingClientRect(); return { x: e.clientX - r.left, y: e.clientY - r.top }; };
    const zoomed = () => this._zoom.z > 1;
    cv.addEventListener("pointerdown", e => {
      if (!this._ptrs.size) this._gesture = false;
      this._ptrs.set(e.pointerId, { ...at(e), sx: at(e).x, sy: at(e).y });
      if (this._ptrs.size === 1 && this._zoneDown(e)) cv.setPointerCapture(e.pointerId);
      if (this._ptrs.size > 1) {
        this._gesture = true;
        if (this._zdrag) { this._putZone(this._zdrag.z); this._zdrag = null; this._draw(); }
        if (this._cut?.drag) { this._cut = this._cutBefore; this._draw(); } // the first finger was starting a pinch, not a cut
      }
    });
    cv.addEventListener("pointermove", e => {
      const p = this._ptrs.get(e.pointerId);
      if (!p) return;
      const q = at(e);
      if (this._zdrag) { if (this._gesture || Math.hypot(q.x - p.sx, q.y - p.sy) >= 4) this._zoneMove(e); return; }
      if (this._ptrs.size === 2) {
        const o = [...this._ptrs].find(([id]) => id !== e.pointerId)[1];
        const d0 = Math.hypot(p.x - o.x, p.y - o.y), d1 = Math.hypot(q.x - o.x, q.y - o.y);
        if (d0 > 10) this._zoomBy(d1 / d0, (q.x + o.x) / 2, (q.y + o.y) / 2, (q.x - p.x) / 2, (q.y - p.y) / 2);
      } else if (this._ptrs.size === 1 && !this._cutting && zoomed()) {
        if (!this._gesture && Math.hypot(q.x - p.sx, q.y - p.sy) < 6) return;
        if (!this._gesture) { this._gesture = true; cv.setPointerCapture(e.pointerId); }
        this._zoomBy(1, q.x, q.y, q.x - p.x, q.y - p.y);
      }
      p.x = q.x; p.y = q.y;
    });
    const up = e => {
      this._ptrs.delete(e.pointerId);
      if (this._zdrag) { this._zdrag = null; this._render(); }
    };
    for (const t of ["pointerup", "pointercancel", "pointerleave"]) cv.addEventListener(t, up);
    cv.addEventListener("touchmove", e => { if (e.touches.length > 1 && e.cancelable) e.preventDefault(); }, { passive: false });
    cv.addEventListener("wheel", e => {
      if (e.ctrlKey || e.metaKey) { // trackpad pinch, or Ctrl/Cmd + wheel
        e.preventDefault();
        const q = at(e), d = Math.max(-40, Math.min(40, e.deltaY * (e.deltaMode ? 16 : 1)));
        this._zoomBy(Math.exp(-d * 0.012), q.x, q.y);
      } else if (zoomed()) {
        e.preventDefault();
        const k = e.deltaMode ? 16 : 1;
        this._zoomBy(1, undefined, undefined, -e.deltaX * k, -e.deltaY * k);
      }
    }, { passive: false });
    const sr = this.shadowRoot;
    sr.getElementById("z-in").addEventListener("click", () => this._zoomBy(1.6));
    sr.getElementById("z-out").addEventListener("click", () => this._zoomBy(1 / 1.6));
    sr.getElementById("z-fit").addEventListener("click", () => this._zoomBy(0));
  }

  _eventXY(e) {
    const cv = this.shadowRoot.getElementById("cv"), entry = this._map;
    if (!entry?.aff) return null;
    const L = this._drawLayout(cv, entry), rect = cv.getBoundingClientRect();
    const v = entry.aff.m2v(L.c.x + (e.clientX - rect.left - L.ox) / L.scale, L.c.y + (e.clientY - rect.top - L.oy) / L.scale);
    return { ...v, pxPerMm: (L.scale * CELL) / 50 };
  }

  _cutLine() {
    const entry = this._map, id = Number(this._sel[0]);
    if (!this._cut || !entry) return null;
    let { a, b } = this._cut;
    const dx = b.x - a.x, dy = b.y - a.y, len = Math.hypot(dx, dy);
    if (len < 150) return null;
    a = { ...a }; b = { ...b };
    if (Math.abs(dy) < Math.abs(dx) * 0.12) a.y = b.y = (a.y + b.y) / 2;
    else if (Math.abs(dx) < Math.abs(dy) * 0.12) a.x = b.x = (a.x + b.x) / 2;
    const ux = (b.x - a.x) / Math.hypot(b.x - a.x, b.y - a.y), uy = (b.y - a.y) / Math.hypot(b.x - a.x, b.y - a.y);
    const inRoom = p => {
      const m = entry.aff.v2m(p.x, p.y), x = Math.floor(m.x / CELL), y = Math.floor(m.y / CELL);
      return x >= 0 && y >= 0 && x < entry.W && y < entry.H && entry.lab[y * entry.W + x] === id;
    };
    const grow = (p, s) => {
      let last = p, miss = 0, q = p;
      for (let i = 0; i < 400 && miss < 6; i++) {
        q = { x: q.x + s * ux * 50, y: q.y + s * uy * 50 };
        if (inRoom(q)) { last = q; miss = 0; } else miss++;
      }
      return last === p ? p : { x: last.x + s * ux * 50, y: last.y + s * uy * 50 };
    };
    let crosses = false;
    for (let t = 0; t <= 1; t += 0.02) if (inRoom({ x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t })) crosses = true;
    if (!crosses) return null;
    return { a: grow(a, -1), b: grow(b, 1) };
  }

  _touching(a, b) {
    const e = this._map;
    if (!e) return false;
    for (let k = 0; k < e.lab.length; k++) {
      if (e.lab[k] !== +a) continue;
      for (let d = 1; d <= 2; d++) for (const n of [k - d, k + d, k - d * e.W, k + d * e.W]) if (e.lab[n] === +b) return true;
    }
    return false;
  }

  _build() {
    this._built = true;
    this.shadowRoot.innerHTML = `
      <style>
        :host { display: block; font-family: var(--paper-font-body1_-_font-family, system-ui, -apple-system, sans-serif); }
        .wrap {
          background: var(--ha-card-background, var(--card-background-color, #fff));
          color: var(--primary-text-color, #1c1f24);
          border-radius: var(--ha-card-border-radius, 14px);
          border: var(--ha-card-border-width, 1px) solid var(--ha-card-border-color, var(--divider-color, rgba(0,0,0,0.12)));
          box-shadow: var(--ha-card-box-shadow, none);
          overflow: hidden;
        }
        .top { display: flex; align-items: center; justify-content: space-between; gap: 8px; padding: 12px 14px 8px; flex-wrap: wrap; }
        .title { display: flex; align-items: center; gap: 8px; font-weight: 600; font-size: 15px; }
        .dot { width: 9px; height: 9px; border-radius: 50%; background: #22c55e; flex-shrink: 0; }
        .dot.busy { background: #0ea5e9; }
        .dot.warn { background: #f59e0b; }
        .meta { font-size: 12px; color: var(--secondary-text-color, #64748b); }
        .bar { display: flex; gap: 8px; padding: 0 14px 10px; flex-wrap: wrap; align-items: center; }
        .seg {
          display: inline-flex;
          background: var(--secondary-background-color, rgba(127,127,127,0.12));
          border-radius: 10px;
          padding: 3px;
          gap: 2px;
        }
        button {
          font: inherit;
          cursor: pointer;
          border: none;
          border-radius: 8px;
          padding: 6px 10px;
          font-size: 12px;
          font-weight: 500;
          color: var(--secondary-text-color, #475569);
          background: transparent;
          display: inline-flex;
          align-items: center;
          gap: 5px;
          transition: background .15s, color .15s, transform .08s;
        }
        button:active { transform: scale(0.97); }
        button:hover { background: rgba(127,127,127,0.14); color: var(--primary-text-color, #0f172a); }
        button.on { background: var(--primary-color, #2563eb); color: #fff; box-shadow: 0 1px 2px rgba(0,0,0,0.16); }
        .canvas-box {
          position: relative;
          background: var(--secondary-background-color, #f1f5f9);
          border-top: 1px solid var(--divider-color, rgba(127,127,127,0.14));
          border-bottom: 1px solid var(--divider-color, rgba(127,127,127,0.14));
          width: 100%;
          height: clamp(420px, 66vh, 620px);
          display: flex;
          align-items: center;
          justify-content: center;
          overflow: hidden;
        }
        canvas { width: 100%; height: 100%; display: block; cursor: crosshair; touch-action: pan-y; }
        .badge {
          position: absolute;
          top: 8px;
          left: 10px;
          background: var(--ha-card-background, rgba(255,255,255,0.9));
          color: var(--primary-text-color, #1e293b);
          border: 1px solid var(--divider-color, rgba(0,0,0,0.12));
          padding: 3px 9px;
          border-radius: 999px;
          font-size: 11px;
          font-weight: 600;
          pointer-events: none;
        }
        .toast {
          position: absolute;
          bottom: 10px;
          left: 50%;
          transform: translateX(-50%);
          background: rgba(15,23,42,0.9);
          color: #fff;
          padding: 6px 13px;
          border-radius: 999px;
          font-size: 12px;
          opacity: 0;
          pointer-events: none;
          transition: opacity .2s;
          white-space: nowrap;
        }
        .toast.show { opacity: 1; }
        .zoom { position: absolute; right: 10px; bottom: 10px; display: flex; flex-direction: column; gap: 4px; }
        .zoom button {
          width: 40px; height: 40px; padding: 0; justify-content: center; font-size: 20px; font-weight: 600; border-radius: 10px;
          background: var(--ha-card-background, var(--card-background-color, #fff)); color: var(--primary-text-color, #1e293b);
          border: 1px solid var(--divider-color, rgba(0,0,0,0.12));
        }
        #z-fit { font-size: 12px; }
        .controls { padding: 12px 14px; display: flex; flex-direction: column; gap: 10px; }
        .btn-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; }
        .ctl {
          justify-content: center;
          padding: 9px 10px;
          border-radius: 10px;
          font-size: 12.5px;
          font-weight: 600;
          background: var(--secondary-background-color, rgba(127,127,127,0.12));
          color: var(--primary-text-color, #1e293b);
          border: 1px solid var(--divider-color, rgba(127,127,127,0.14));
        }
        .ctl:hover { background: rgba(127,127,127,0.2); }
        .ctl.pri {
          background: var(--primary-color, #2563eb);
          color: #fff;
          border-color: transparent;
        }
        .ctl.pri:hover { filter: brightness(1.06); }
        .ctl.sm { padding: 7px 8px; font-size: 12px; font-weight: 500; }
        .sets { display: grid; grid-template-columns: auto 1fr; gap: 6px 10px; align-items: center; }
        .sets .seg, .tune .seg { display: flex; }
        .sets .seg button, .tune .seg button { flex: 1 1 0; justify-content: center; padding: 7px 4px; }
        .tune { display: grid; grid-template-columns: auto 1fr; gap: 6px 10px; align-items: center; width: 100%; }
        .badge2 { top: auto; bottom: 8px; max-width: calc(100% - 20px); white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
        .hint { font-size: 11.5px; font-weight: 600; color: var(--secondary-text-color, #64748b); white-space: nowrap; }
        .seg { flex-wrap: wrap; }
        .editor { padding: 12px 14px; display: flex; flex-direction: column; gap: 10px; }
        .row { display: flex; gap: 8px; flex-wrap: wrap; align-items: center; }
        .row > input, .row > select {
          flex: 1 1 140px; min-width: 0; font: inherit; font-size: 14px; padding: 9px 10px; border-radius: 10px;
          border: 1px solid var(--divider-color, rgba(127,127,127,0.3));
          background: var(--secondary-background-color, rgba(127,127,127,0.12));
          color: var(--primary-text-color, #1e293b);
        }
        .row > label { flex: 1 1 140px; display: flex; flex-direction: column; gap: 4px; font-size: 12px; color: var(--secondary-text-color, #64748b); }
        .row > label > select {
          font: inherit; font-size: 14px; padding: 9px 10px; border-radius: 10px; border: 1px solid var(--divider-color, rgba(127,127,127,0.3));
          background: var(--secondary-background-color, rgba(127,127,127,0.12)); color: var(--primary-text-color, #1e293b);
        }
        .alert { margin: 0 14px 10px; padding: 10px 12px; border-radius: 10px; font-size: 13px; line-height: 1.4; background: rgba(220,38,38,0.12); border: 1px solid rgba(220,38,38,0.45); color: var(--primary-text-color, #1e293b); }
        .tip { font-size: 12.5px; color: var(--secondary-text-color, #64748b); }
        [hidden] { display: none !important; }
        button:disabled { opacity: .45; pointer-events: none; }
        .canvas-box > .busy { position: absolute; inset: 0; display: flex; align-items: center; justify-content: center; background: rgba(15,23,42,0.45); color: #fff; font-size: 14px; font-weight: 600; text-align: center; padding: 20px; }
      </style>
      <div class="wrap">
        <div class="top">
          <div class="title"><span class="dot" id="dot"></span><span>L60</span><span class="meta" id="status"></span></div>
          <div class="meta" id="stats"></div>
        </div>
        <div class="alert" id="alert" hidden></div>
        <div class="bar">
          <div class="seg">
            <button data-mode="pin">${svg("pin", 13)}<span>Pin &amp; Go</span></button>
            <button data-mode="rooms">${svg("rooms", 13)}<span>Rooms</span></button>
            <button data-mode="spot">${svg("spot", 13)}<span>Spot</span></button>
            <button data-mode="edit">${svg("cut", 13)}<span>Edit</span></button>
          </div>
          <button class="ctl pri sm" id="clean-rooms-btn" hidden>Clean</button>
        </div>
        <div class="canvas-box">
          <canvas id="cv"></canvas>
          <div class="badge" id="badge" hidden></div>
          <div class="badge badge2" id="badge2" hidden></div>
          <div class="zoom">
            <button id="z-in" aria-label="Zoom in" title="Zoom in">+</button>
            <button id="z-out" aria-label="Zoom out" title="Zoom out">&minus;</button>
            <button id="z-fit" aria-label="Show whole map" title="Show whole map">Fit</button>
          </div>
          <div class="toast" id="toast"></div>
          <div class="busy" id="busy" hidden></div>
        </div>
        <div class="editor" id="editor" hidden>
          <div class="tip" id="tip"></div>
          <div class="row" id="ed-name"><input id="rname" maxlength="23" placeholder="Room name" aria-label="Room name"></div>
          <div class="row" id="ed-add"><button class="ctl sm" id="ez-add"><span>+ No-go zone</span></button><button class="ctl sm" id="ed-table">${svg("table", 14)}<span>Saved zone</span></button></div>
          <div class="sets" id="ez-when">
            <span class="hint">Keep out</span>
            <div class="seg"><button data-when="always">Always</button><button data-when="away">Nobody home</button><button data-when="off">Off</button></div>
          </div>
          <div class="row">
            <button class="ctl pri" id="ed-save">${svg("save")}<span>Save</span></button>
            <button class="ctl" id="ed-split">${svg("cut")}<span>Split</span></button>
            <button class="ctl pri" id="ed-cut">${svg("cut")}<span>Cut here</span></button>
            <button class="ctl pri" id="ed-merge">${svg("merge")}<span>Merge</span></button>
            <button class="ctl pri" id="ez-save">${svg("save")}<span>Save zones</span></button>
            <button class="ctl" id="ez-del"><span>Delete zone</span></button>
            <button class="ctl" id="ed-cancel"><span>Cancel</span></button>
          </div>
        </div>
        <div class="editor" id="spot" hidden>
          <div class="tip" id="spot-tip"></div>
          <div class="row">
            <button class="ctl pri" id="sp-go">${svg("play")}<span>Clean here</span></button>
            <button class="ctl" id="sp-table">${svg("table")}<span>Save preset zone</span></button>
          </div>
        </div>
        <div class="controls" id="controls">
          <div class="btn-grid">
            <button class="ctl pri" id="btn-pri">${svg("play")}<span>Start</span></button>
            <button class="ctl" id="btn-dock">${svg("dock")}<span>Dock</span></button>
            <button class="ctl" id="btn-locate">${svg("locate")}<span>Locate</span></button>
          </div>
          <div class="sets">
            <span class="hint">Suction</span>
            <div class="seg">${FANS.map(f => `<button data-fan="${f}">${f}</button>`).join("")}</div>
            <span class="hint">Carpet boost</span>
            <div class="seg"><button data-boost="on">On</button><button data-boost="off">Off</button></div>
          </div>
          <div class="tip" id="set-tip"></div>
          <button class="ctl" id="btn-preset">${svg("table")}<span>Clean saved zone</span></button>
        </div>
      </div>
    `;
    const sr = this.shadowRoot, on = (id, fn) => sr.getElementById(id).addEventListener("click", fn), all = (q, fn) => sr.querySelectorAll(q).forEach(b => b.addEventListener("click", () => fn(b)));
    all("[data-mode]", b => {
      if (this._busy) return;
      this._mode = b.dataset.mode;
      this._selectedRooms.clear();
      this._sel = []; this._cutting = false; this._cut = null; this._zs = null; this._zi = -1; this._box = null;
      if (this._mode === "spot") this._newBox();
      this._render();
    });
    all("[data-fan]", b => this._set("fan", "fan", b.dataset.fan, `Suction: ${b.dataset.fan}`));
    all("[data-boost]", b => this._set("boost", "boostiq", b.dataset.boost, `Carpet boost ${b.dataset.boost}`));
    on("clean-rooms-btn", () => {
      const ids = [...this._selectedRooms];
      if (!ids.length) return;
      this._send("room_clean", { rooms: ids.map(Number), map_id: this._map.id }, `Cleaning ${ids.map(i => this._roomName(i)).join(", ")}`);
      this._selectedRooms.clear();
      this._render();
    });
    on("sp-go", () => this._box && this._cleanBox(this._box, "Cleaning the box"));
    on("sp-table", () => this._hass.callService("input_text", "set_value", { entity_id: TABLE, value: this._boxText() })
      .then(() => this._toast("Saved preset zone"), () => this._toast("Not saved: Home Assistant refused it")));
    on("btn-preset", () => {
      const t = this._tableArea();
      if (t) { this._cleanBox(t, "Cleaning saved zone"); return; }
      this._mode = "spot"; this._box = null; this._newBox(); this._render();
      this._toast("First mark the zone, then save it");
    });
    // After a pause the L60 takes "start" as "carry on with the same clean".
    on("btn-pri", () => this._mode === "rooms" && this._selectedRooms.size && !["cleaning", "paused"].includes(this._state()) ? this.shadowRoot.getElementById("clean-rooms-btn").click() : this._state() === "cleaning" ? this._send("pause", "1", "Pausing") : this._send("start", "1", this._state() === "paused" ? "Carrying on" : "Starting"));
    on("btn-dock", () => this._send("dock", "1", "Going to the dock"));
    on("btn-locate", () => this._send("locate", "1", "Beeping for 4 seconds"));
    on("ed-save", () => this._saveRoom());
    on("ez-add", () => this._addZone());
    on("ed-table", () => { this._mode = "spot"; this._zs = null; this._zi = -1; this._sel = []; this._box = this._tableArea(); if (!this._box) this._newBox(); this._render(); });
    all("[data-when]", b => { this._zs ||= this._stored(); this._zs[this._zi].when = b.dataset.when; this._render(); });
    on("ez-save", () => this._saveZones());
    on("ez-del", () => { this._zs ||= this._stored(); this._zs.splice(this._zi, 1); this._zi = -1; this._render(); });
    on("ed-split", () => { this._cutting = true; this._cut = null; this._render(); });
    on("ed-cut", () => this._split());
    on("ed-merge", () => this._merge());
    on("ed-cancel", () => { if (this._cutting) { this._cutting = false; this._cut = null; } else { this._sel = []; this._zs = null; this._zi = -1; } this._render(); });

    const cv = sr.getElementById("cv");
    cv.addEventListener("click", e => this._onCanvasClick(e));
    this._bindZoom(cv);
    cv.addEventListener("pointerdown", e => {
      if (!this._cutting || this._busy || this._ptrs.size > 1) return;
      this._cutBefore = this._cut && { a: this._cut.a, b: this._cut.b };
      const v = this._eventXY(e);
      if (!v) return;
      cv.setPointerCapture(e.pointerId);
      const near = p => p && Math.hypot(p.x - v.x, p.y - v.y) * v.pxPerMm < 26;
      if (near(this._cut?.a)) this._cut.drag = "a";
      else if (near(this._cut?.b)) this._cut.drag = "b";
      else this._cut = { a: { x: v.x, y: v.y }, b: { x: v.x, y: v.y }, drag: "b" };
    });
    cv.addEventListener("pointermove", e => {
      if (!this._cut?.drag) return;
      const v = this._eventXY(e);
      if (v) { this._cut[this._cut.drag] = { x: v.x, y: v.y }; this._draw(); }
    });
    const end = () => { if (this._cut?.drag) { this._cut.drag = null; this._render(); } };
    cv.addEventListener("pointerup", end);
    cv.addEventListener("pointercancel", end);
    new ResizeObserver(() => this._draw()).observe(cv.parentElement);
  }

  _onCanvasClick(e) {
    const entry = this._map, v = this._eventXY(e);
    if (!v || this._busy || this._cutting || this._gesture) return;
    if (this._mode === "edit") {
      const zi = this._sel.length ? -1 : this._zoneAt(v);
      if (zi >= 0 || this._zi >= 0) { this._zi = zi; this._render(); return; }
      if (this._zs) return; // unsaved zones: save or cancel first
      const id = this._roomAt(entry, v);
      if (id) this._selectRoom(id);
    } else if (this._mode === "pin") {
      if (!this._roomAt(entry, v)) return;
      if (!["docked", "idle", "paused"].includes(this._state())) { this._toast(this._unreachable() || "It is busy. Pause or dock it first"); return; }
      this._lastPin = { x: v.x, y: v.y };
      this._send("goto", { x: m3(v.x), y: m3(v.y), map_id: entry.id }, "Going there to clean a 60 cm spot");
      this._draw();
    } else if (this._mode === "spot") { this._newBox(v); this._render(); }
    else {
      const id = this._roomAt(entry, v);
      if (!id) return;
      if (!this._selectedRooms.delete(id)) this._selectedRooms.add(id);
      this._render();
    }
  }

  _draw() {
    const cv = this.shadowRoot.getElementById("cv"), entry = this._map;
    if (!cv || !entry) return;
    const L = this._drawLayout(cv, entry), ctx = cv.getContext("2d"), edit = this._mode === "edit";
    ctx.setTransform(L.dpr, 0, 0, L.dpr, 0, 0);
    ctx.clearRect(0, 0, L.cw, L.ch);
    const picked = edit ? this._sel : this._mode === "rooms" ? [...this._selectedRooms] : [];
    if (entry.floor) this._plan(ctx, L, entry, picked);
    else ctx.drawImage(entry.img, L.c.x, L.c.y, L.c.w, L.c.h, L.ox, L.oy, L.dw, L.dh);
    const at = (x, y) => { const m = entry.aff.v2m(x, y); return { x: L.ox + (m.x - L.c.x) * L.scale, y: L.oy + (m.y - L.c.y) * L.scale }; };
    const rect = z => { const a = at(z.x0, z.y0), b = at(z.x1, z.y1); return [Math.min(a.x, b.x), Math.min(a.y, b.y), Math.abs(a.x - b.x), Math.abs(a.y - b.y)]; };
    const grips = z => { for (const [hx, hy] of this._handles(z)) { const p = at(z[hx], z[hy]); ctx.beginPath(); ctx.arc(p.x, p.y, 7, 0, Math.PI * 2); ctx.fillStyle = "#fff"; ctx.fill(); ctx.lineWidth = 2.5; ctx.stroke(); } };
    const pill = (text, x, y, bg) => {
      ctx.font = "600 11px system-ui, sans-serif";
      const w = ctx.measureText(text).width;
      ctx.fillStyle = bg; ctx.beginPath(); ctx.roundRect(x - w / 2 - 6, y - 9, w + 12, 18, 6); ctx.fill();
      ctx.fillStyle = "#fff"; ctx.fillText(text, x - w / 2, y + 4);
    };

    // The track of the current clean, or of the last one, as wide as the robot
    const path = this._trail.path || [];
    if (!edit && path.length > 1) {
      ctx.beginPath();
      for (const [, x, y, , up] of path) { const p = at(x * 1000, y * 1000); up ? ctx.moveTo(p.x, p.y) : ctx.lineTo(p.x, p.y); }
      ctx.strokeStyle = "rgba(15,23,42,0.30)";
      ctx.lineWidth = Math.max(2.5, (this._trail.robot_w || 0.33) * 1000 * L.scale * CELL / 50);
      ctx.lineJoin = ctx.lineCap = "round";
      ctx.stroke();
    }

    if (this._mode === "rooms" || edit) {
      const k = CELL * L.scale;
      ctx.imageSmoothingEnabled = false;
      if (!entry.floor) for (const id of picked) ctx.drawImage(this._mask(entry, id, "rgba(29,78,216,0.62)"), L.ox - L.c.x * L.scale, L.oy - L.c.y * L.scale, entry.W * k, entry.H * k);
      ctx.imageSmoothingEnabled = true;
      for (const [id, c] of Object.entries(entry.centre)) pill(this._roomName(id), L.ox + (c.x * CELL - L.c.x) * L.scale, L.oy + (c.y * CELL - L.c.y) * L.scale, picked.includes(id) ? "#1d4ed8" : "rgba(15,23,42,0.85)");
      if (this._cutting && this._cut) {
        const line = this._cutLine();
        if (line) {
          const p = at(line.a.x, line.a.y), q = at(line.b.x, line.b.y);
          for (const [w, col] of [[5, "#fff"], [2.5, "#dc2626"]]) { ctx.beginPath(); ctx.moveTo(p.x, p.y); ctx.lineTo(q.x, q.y); ctx.lineWidth = w; ctx.strokeStyle = col; ctx.stroke(); }
        }
        for (const v of [this._cut.a, this._cut.b]) { const p = at(v.x, v.y); ctx.beginPath(); ctx.arc(p.x, p.y, 8, 0, Math.PI * 2); ctx.fillStyle = "#dc2626"; ctx.fill(); ctx.lineWidth = 2; ctx.strokeStyle = "#fff"; ctx.stroke(); }
      }
    }

    this._zones().forEach((z, i) => {
      if (!edit && z.when === "off") return; // switched off
      const inactive = !edit && z.when === "away" && !this._away();
      const r = rect(z), on = edit && i === this._zi, [line, fill] = inactive ? ZONE.off : ZONE[z.when];
      ctx.fillStyle = fill; ctx.fillRect(...r);
      ctx.lineWidth = on ? 3 : (inactive ? 1.4 : 1.8); ctx.strokeStyle = line; ctx.setLineDash(z.when === "always" || on ? [] : [5, 4]); ctx.strokeRect(...r); ctx.setLineDash([]);
      if (on) grips(z);
    });

    const table = this._tableArea();
    if (table && (this._mode === "spot" || this._mode === "pin")) {
      const r = rect(table);
      ctx.lineWidth = 1.8; ctx.strokeStyle = "#15803d"; ctx.setLineDash([5, 4]); ctx.strokeRect(...r); ctx.setLineDash([]);
      pill("Saved zone", r[0] + r[2] / 2, r[1] + r[3] / 2, "#15803d");
    }
    if (this._mode === "spot" && this._box) {
      const r = rect(this._box);
      ctx.fillStyle = "rgba(29,78,216,0.28)"; ctx.fillRect(...r);
      ctx.lineWidth = 3; ctx.strokeStyle = "#1d4ed8"; ctx.strokeRect(...r);
      grips(this._box);
    }
    if (this._lastPin && this._mode === "pin") {
      const p = at(this._lastPin.x, this._lastPin.y);
      ctx.lineWidth = 2.5; ctx.strokeStyle = ctx.fillStyle = "#ef4444";
      ctx.beginPath(); ctx.arc(p.x, p.y, 10, 0, Math.PI * 2); ctx.stroke();
      ctx.beginPath(); ctx.arc(p.x, p.y, 3, 0, Math.PI * 2); ctx.fill();
    }
    const pos = this._position();
    if (pos && !edit) {
      const p = at(pos.x, pos.y);
      if (this._moving()) { ctx.beginPath(); ctx.arc(p.x, p.y, 15, 0, Math.PI * 2); ctx.fillStyle = "rgba(37,99,235,0.22)"; ctx.fill(); }
      ctx.beginPath(); ctx.arc(p.x, p.y, 8.5, 0, Math.PI * 2); ctx.fillStyle = "#fff"; ctx.fill();
      ctx.lineWidth = 2.5; ctx.strokeStyle = "#1d4ed8"; ctx.stroke();
      ctx.beginPath(); ctx.arc(p.x, p.y, 3, 0, Math.PI * 2); ctx.fillStyle = "#1d4ed8"; ctx.fill();
    }
  }

  _away() { return this._nogo?.profile === "away" && Array.isArray(this._nogo.away_zones); }

  // On the dock: the dock's place. Otherwise the last point of its track. A clean starts with an empty
  // track until the vacuum has found its position (about 20 s), so until then use the last known place.
  _position() {
    const vs = this._state(), a = this._st(E.failsafe)?.attributes?.pose, p = this._trail.path?.at(-1);
    if (vs === "offline") return null;
    if (p && vs !== "docked") return { x: p[1] * 1000, y: p[2] * 1000 };
    return Array.isArray(a) ? { x: a[0] * 1000, y: a[1] * 1000 } : null;
  }

  _problem() {
    const l = this._st(E.link), fs = this._st(E.failsafe)?.state, err = this._val(E.error)?.replace(/^EXCEPTION_/, "");
    if (l?.state !== "on") {
      const t = l?.attributes?.offline_since || l?.attributes?.last_seen;
      return `The vacuum is offline${t ? ` since ${new Date(t).toLocaleString([], { day: "numeric", month: "short", hour: "2-digit", minute: "2-digit" })}` : ""}. The map shows its last known state`;
    }
    if (fs === "offline") return "The vacuum is connected but not taking commands";
    if (err && !["NONE", "0", "none"].includes(err)) return ERRORS[err] || `Error: ${err.replace(/_/g, " ").toLowerCase()}`;
    return fs === "failed" ? "It could not get back to the dock. Carry it there" : "";
  }

  _render() {
    const sr = this.shadowRoot, vs = this._state(), $ = id => sr.getElementById(id), show = (id, v) => { $(id).hidden = !v; };
    const bad = this._problem(), path = this._trail.path || [];
    $("dot").className = "dot" + (bad ? " warn" : this._moving() ? " busy" : "");
    $("status").textContent = `· ${vs}${vs === "docked" && this._val(E.state) === "charging" ? ", charging" : ""}`;
    const mins = vs === "cleaning" && path.length > 1 ? Math.round((path.at(-1)[0] - path[0][0]) / 60) : 0;
    $("stats").textContent = `${this._val(E.battery) ?? "--"}%${mins ? ` · ${mins} min` : ""}`;
    show("alert", !!bad);
    $("alert").textContent = bad;
    sr.querySelectorAll("[data-mode]").forEach(b => b.classList.toggle("on", b.dataset.mode === this._mode));
    show("clean-rooms-btn", this._mode === "rooms" && this._selectedRooms.size > 0);
    $("clean-rooms-btn").textContent = `Clean (${this._selectedRooms.size})`;
    const nSel = this._mode === "rooms" ? this._selectedRooms.size : 0;
    const [icon, text] = vs === "cleaning" ? ["pause", "Pause"] : vs === "paused" ? ["play", "Resume"] : nSel ? ["play", `Clean ${nSel} room${nSel > 1 ? "s" : ""}`] : ["play", "Start"];
    if (this._pri !== text) { this._pri = text; $("btn-pri").innerHTML = `${svg(icon)}<span>${text}</span>`; }
    const fan = this._shown("fan", E.fan), boost = this._shown("boost", E.boost);
    sr.querySelectorAll("[data-fan]").forEach(b => b.classList.toggle("on", b.dataset.fan === fan));
    sr.querySelectorAll("[data-boost]").forEach(b => b.classList.toggle("on", b.dataset.boost === boost));

    show("badge2", !!fan && this._mode !== "edit");
    $("badge2").textContent = `${fan} suction${boost === "on" ? ", carpet boost" : ""}`;
    $("set-tip").textContent = `Suction is ${fan ? `set to ${fan}` : "not reported"}.${boost === "on" && fan !== "Max" ? " It goes up by itself on carpet." : ""} Start cleans the whole house. Pin & Go cleans a 60 cm spot where you tap.`;

    const edit = this._mode === "edit", spot = this._mode === "spot", n = this._sel.length;
    show("editor", edit); show("controls", !edit); show("spot", spot); show("btn-preset", !spot);
    const [bw, bh] = this._boxSize(), size = bw < 0.5 || bh < 0.5 ? "small" : bw > 12 || bh > 12 ? "big" : "";
    $("sp-go").disabled = $("sp-table").disabled = !this._box || !!size;
    if (spot) $("spot-tip").textContent = size === "small" ? "Make the box at least 50 cm on each side." : size ? "Make the box at most 12 m on each side." : `Drag the box to move it, drag a white corner to resize it, or tap where it should go. Now ${bw.toFixed(1)} × ${bh.toFixed(1)} m.`;
    const zsel = this._zi >= 0 ? this._zones()[this._zi] : null, zoning = !!zsel || !!this._zs, touch = n === 2 && this._touching(...this._sel);
    for (const id of ["ed-name", "ed-save", "ed-split"]) show(id, n === 1 && !this._cutting);
    show("ed-cut", this._cutting); show("ed-merge", touch); show("ed-cancel", n > 0 || zoning);
    show("ed-add", n === 0 && !!this._nogo); show("ez-save", !!this._zs); show("ez-del", !!zsel); show("ez-when", !!zsel); show("ed-table", !zoning);
    sr.querySelectorAll("[data-when]").forEach(b => b.classList.toggle("on", b.dataset.when === zsel?.when));
    $("ed-cut").disabled = !(this._cutting && this._cutLine());
    const nm = i => this._roomName(this._sel[i]);
    if (edit) $("tip").textContent = this._cutting ? `Drag a line across ${nm(0)} where the wall or doorway is. Drag either end to adjust it. The cut always goes right across the room.`
      : n === 2 && !touch ? `${nm(0)} and ${nm(1)} do not touch, so they cannot be merged.`
      : n === 2 ? `Merge ${nm(0)} and ${nm(1)} into one room?`
      : n === 1 ? "Rename this room or split it. Save to send the name to the vacuum."
      : zsel ? `${zsel.spot ? `Trouble spot${zsel.n ? `, stuck here ${zsel.n} time${zsel.n > 1 ? "s" : ""}` : ", marked by hand"}` : "No-go zone"}. Drag it to move, drag a white corner to resize, or choose when to keep out.${this._zs ? " Nothing changes on the vacuum until you save." : ""}`
      : this._zs ? "Zones changed. Save them, or cancel."
      : "Tap a room to rename or split it. Tap two that touch to merge them. Tap a zone to move, resize or delete it. Red: always. Orange: only while nobody is home. Grey: off.";
    const spots = this._away() ? this._nogo.away_zones.filter(z => z.on).length : 0;
    show("badge", spots > 0 || this._nogo?.pending);
    $("badge").textContent = this._nogo?.pending ? "No-go zones waiting to be sent" : `Nobody home: avoiding ${spots} trouble spot${spots > 1 ? "s" : ""}`;
    show("busy", !!this._busy);
    $("busy").textContent = this._busy ? `${this._busy} This can take up to two minutes. The vacuum stays where it is.` : "";
    this._zoomUi();
    this._draw();
  }
}

customElements.define("l60-vacuum-card", L60VacuumCard);
