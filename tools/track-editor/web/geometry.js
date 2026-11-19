// Pure maths for the track editor: no DOM, so `node --test` covers it.
//
// The track frame is the source grid shifted so the start line is the
// origin (x east, y north, no rotation): grid = origin + (x, y).
// Stations are ~1 m apart; `left` is the unit vector to the left of the
// direction of travel, so the tangent is (left_y, -left_x).

/** Grid point [E, N] of a frame point. */
export function frameToGrid(origin, x, y) {
  return [origin[0] + x, origin[1] + y];
}

/** Frame point [x, y] of a grid point. */
export function gridToFrame(origin, p) {
  return [p[0] - origin[0], p[1] - origin[1]];
}

/** Rounds to the centimetre (the edits file's precision). */
export function cm(v) {
  return Math.round(v * 100) / 100;
}

/** s wrapped into [0, length). */
export function wrapS(s, length) {
  if (!(length > 0)) return s;
  const w = s % length;
  return w < 0 ? w + length : w;
}

/** Signed distance from a to b along a closed lap, in (-length/2, length/2]. */
export function deltaS(a, b, length) {
  let d = wrapS(b - a, length);
  if (d > length / 2) d -= length;
  return d;
}

const COLS = [
  's', 'x', 'y', 'z', 'bank_deg', 'half_width', 'curvature', 'left_x', 'left_y',
  'kerb_strip_left', 'kerb_strip_right', 'runoff_left_depth', 'runoff_right_depth', 'verge_left', 'verge_right',
];

/**
 * A built track ready to draw and query: the station columns as typed
 * arrays, the asphalt edges, the kerb and run-off outlines, a spatial
 * index over the centreline.
 */
export function prepareTrack(g) {
  const st = g.stations || {};
  const n = (st.s || []).length;
  const t = { raw: g, n, build: g.build || 'current', length: g.length || (n ? st.s[n - 1] + 1 : 0) };
  for (const c of COLS) t[c] = Float64Array.from(st[c] || new Array(n).fill(0));
  t.kerb_left = Uint8Array.from(st.kerb_left || new Array(n).fill(0));
  t.kerb_right = Uint8Array.from(st.kerb_right || new Array(n).fill(0));
  t.runoff_left = Uint8Array.from(st.runoff_left || new Array(n).fill(0));
  t.runoff_right = Uint8Array.from(st.runoff_right || new Array(n).fill(0));
  t.origin = g.frame && g.frame.origin ? g.frame.origin : [0, 0, 0];
  t.hasFrame = !!(g.frame && g.frame.origin);
  // Asphalt edges: the server's if it sends them, else half the width
  // along the banked plane, projected.
  const e = g.edges;
  if (e && e.left_x && e.left_x.length === n) {
    t.lex = Float64Array.from(e.left_x);
    t.ley = Float64Array.from(e.left_y);
    t.rex = Float64Array.from(e.right_x);
    t.rey = Float64Array.from(e.right_y);
  } else {
    t.lex = new Float64Array(n); t.ley = new Float64Array(n);
    t.rex = new Float64Array(n); t.rey = new Float64Array(n);
    for (let i = 0; i < n; i++) {
      const h = t.half_width[i] * Math.cos((t.bank_deg[i] * Math.PI) / 180);
      t.lex[i] = t.x[i] + h * t.left_x[i]; t.ley[i] = t.y[i] + h * t.left_y[i];
      t.rex[i] = t.x[i] - h * t.left_x[i]; t.rey[i] = t.y[i] - h * t.left_y[i];
    }
  }
  // Outer edge of the kerb strip and of the run-off, each side.
  t.klx = new Float64Array(n); t.kly = new Float64Array(n);
  t.krx = new Float64Array(n); t.kry = new Float64Array(n);
  t.olx = new Float64Array(n); t.oly = new Float64Array(n);
  t.orx = new Float64Array(n); t.ory = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    const lx = t.left_x[i], ly = t.left_y[i];
    const kl = t.kerb_strip_left[i], kr = t.kerb_strip_right[i];
    t.klx[i] = t.lex[i] + kl * lx; t.kly[i] = t.ley[i] + kl * ly;
    t.krx[i] = t.rex[i] - kr * lx; t.kry[i] = t.rey[i] - kr * ly;
    t.olx[i] = t.klx[i] + t.runoff_left_depth[i] * lx; t.oly[i] = t.kly[i] + t.runoff_left_depth[i] * ly;
    t.orx[i] = t.krx[i] - t.runoff_right_depth[i] * lx; t.ory[i] = t.kry[i] - t.runoff_right_depth[i] * ly;
  }
  t.bbox = bboxOf(t.x, t.y, 40);
  t.index = new PointIndex(t.x, t.y, 16);
  t.names = Array.isArray(g.names) ? g.names : [];
  return t;
}

/** [minx, miny, maxx, maxy] of points, grown by pad. */
export function bboxOf(xs, ys, pad = 0) {
  let a = Infinity, b = Infinity, c = -Infinity, d = -Infinity;
  for (let i = 0; i < xs.length; i++) {
    if (xs[i] < a) a = xs[i];
    if (xs[i] > c) c = xs[i];
    if (ys[i] < b) b = ys[i];
    if (ys[i] > d) d = ys[i];
  }
  if (a === Infinity) return [-100, -100, 100, 100];
  return [a - pad, b - pad, c + pad, d + pad];
}

/** A uniform grid of buckets over points, for nearest-point queries. */
export class PointIndex {
  constructor(xs, ys, cell = 16) {
    this.xs = xs; this.ys = ys; this.cell = cell;
    const [x0, y0, x1, y1] = bboxOf(xs, ys, cell);
    this.x0 = x0; this.y0 = y0;
    this.cols = Math.max(1, Math.ceil((x1 - x0) / cell));
    this.rows = Math.max(1, Math.ceil((y1 - y0) / cell));
    const counts = new Uint32Array(this.cols * this.rows + 1);
    const key = new Uint32Array(xs.length);
    for (let i = 0; i < xs.length; i++) {
      key[i] = this.key(this.col(xs[i]), this.row(ys[i]));
      counts[key[i] + 1]++;
    }
    for (let k = 1; k < counts.length; k++) counts[k] += counts[k - 1];
    this.start = counts.slice();
    this.items = new Uint32Array(xs.length);
    const fill = counts.slice();
    for (let i = 0; i < xs.length; i++) this.items[fill[key[i]]++] = i;
  }
  col(x) { return Math.min(this.cols - 1, Math.max(0, Math.floor((x - this.x0) / this.cell))); }
  row(y) { return Math.min(this.rows - 1, Math.max(0, Math.floor((y - this.y0) / this.cell))); }
  key(c, r) { return r * this.cols + c; }

  /** The nearest point: {i, d}, or {i: -1, d: Infinity} with no points. */
  nearest(x, y) {
    let best = -1, bd = Infinity;
    if (!this.xs.length) return { i: -1, d: Infinity };
    // Rings of cells round the point's cell, clamped onto the grid (a point
    // far outside starts at the nearest cell: cells k rings out are still
    // at least (k - 1) cells away), until the best distance is inside the
    // searched radius. At most the grid's size in rings, whatever the
    // point's distance (a point a continent away once looped for ever).
    const c0 = this.col(x), r0 = this.row(y);
    const maxRing = Math.max(this.cols, this.rows);
    // How far outside the grid the point is (0 inside): no cell is nearer.
    const ox = Math.max(this.x0 - x, 0, x - (this.x0 + this.cols * this.cell));
    const oy = Math.max(this.y0 - y, 0, y - (this.y0 + this.rows * this.cell));
    const out = Math.hypot(ox, oy);
    for (let ring = 0; ring <= maxRing; ring++) {
      for (let r = Math.max(0, r0 - ring); r <= Math.min(this.rows - 1, r0 + ring); r++) {
        const edge = r === r0 - ring || r === r0 + ring;
        for (let c = c0 - ring; c <= c0 + ring; c += edge ? 1 : 2 * ring || 1) {
          if (c < 0 || c >= this.cols) continue;
          const k = this.key(c, r);
          for (let j = this.start[k]; j < this.start[k + 1]; j++) {
            const i = this.items[j];
            const dx = this.xs[i] - x, dy = this.ys[i] - y;
            const d = dx * dx + dy * dy;
            if (d < bd) { bd = d; best = i; }
          }
        }
      }
      // Everything not yet searched is at least `ring * cell` away.
      if (best >= 0 && Math.sqrt(bd) <= Math.max(ring * this.cell, out)) break;
    }
    return { i: best, d: Math.sqrt(bd) };
  }
}

/**
 * Where a frame point is on the lap: the nearest station `i`, `s` refined
 * along the tangent, `offset` from the centreline (left +), `dist` to it.
 */
export function locate(t, x, y) {
  const { i, d } = t.index.nearest(x, y);
  if (i < 0) return null;
  const dx = x - t.x[i], dy = y - t.y[i];
  const along = dx * t.left_y[i] - dy * t.left_x[i];
  const offset = dx * t.left_x[i] + dy * t.left_y[i];
  return { i, s: wrapS(t.s[i] + along, t.length), offset, dist: d };
}

/** The station nearest a distance along the lap. */
export function stationAtS(t, s) {
  const n = t.n;
  if (!n) return -1;
  s = wrapS(s, t.length);
  const a = t.s;
  let lo = 0, hi = n - 1;
  if (s >= a[hi]) return s - a[hi] < t.length - s ? hi : 0;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (a[mid] <= s) lo = mid; else hi = mid;
  }
  return s - a[lo] <= a[hi] - s ? lo : hi;
}

/** s of a grid point on a track (nearest station, refined), or null. */
export function sOfGrid(t, p) {
  if (!t || !p) return null;
  const [x, y] = gridToFrame(t.origin, p);
  const l = locate(t, x, y);
  return l ? l.s : null;
}

/** The station indices from one s to another in driving order (wrapping at the line). */
export function stretch(t, sFrom, sTo) {
  const a = stationAtS(t, sFrom), b = stationAtS(t, sTo);
  const out = [];
  if (a < 0) return out;
  let i = a;
  for (let k = 0; k <= t.n; k++) {
    out.push(i);
    if (i === b) break;
    i = (i + 1) % t.n;
  }
  return out;
}

/** Distance from a point to segment ab, and where along it (0..1). */
export function segmentDistance(px, py, ax, ay, bx, by) {
  const vx = bx - ax, vy = by - ay;
  const len2 = vx * vx + vy * vy;
  let u = len2 > 0 ? ((px - ax) * vx + (py - ay) * vy) / len2 : 0;
  u = Math.max(0, Math.min(1, u));
  const qx = ax + u * vx, qy = ay + u * vy;
  return { d: Math.hypot(px - qx, py - qy), u, x: qx, y: qy };
}

/** Nearest place on a polyline of [x, y] points: {d, seg, u, x, y}. */
export function polylineDistance(points, px, py, closed = false) {
  let best = { d: Infinity, seg: -1, u: 0, x: 0, y: 0 };
  if (points.length === 1) {
    return { d: Math.hypot(px - points[0][0], py - points[0][1]), seg: 0, u: 0, x: points[0][0], y: points[0][1] };
  }
  const m = closed ? points.length : points.length - 1;
  for (let k = 0; k < m; k++) {
    const a = points[k], b = points[(k + 1) % points.length];
    const r = segmentDistance(px, py, a[0], a[1], b[0], b[1]);
    if (r.d < best.d) best = { ...r, seg: k };
  }
  return best;
}

/** Whether a point is inside a polygon of [x, y] points (even-odd). */
export function pointInPolygon(points, px, py) {
  let inside = false;
  for (let i = 0, j = points.length - 1; i < points.length; j = i++) {
    const [xi, yi] = points[i], [xj, yj] = points[j];
    if (yi > py !== yj > py && px < ((xj - xi) * (py - yi)) / (yj - yi) + xi) inside = !inside;
  }
  return inside;
}

/**
 * Douglas-Peucker: the indices of the points of a polyline to keep so no
 * dropped point is further than `tol` from the kept line. Iterative.
 */
export function simplify(xs, ys, tol, from = 0, to = xs.length - 1) {
  const n = to - from + 1;
  if (n <= 2) return Uint32Array.from(n === 2 ? [from, to] : n === 1 ? [from] : []);
  const keep = new Uint8Array(n);
  keep[0] = 1; keep[n - 1] = 1;
  const stack = [from, to];
  const tol2 = tol * tol;
  while (stack.length) {
    const b = stack.pop(), a = stack.pop();
    const ax = xs[a], ay = ys[a], vx = xs[b] - ax, vy = ys[b] - ay;
    const len2 = vx * vx + vy * vy;
    let worst = -1, wd = tol2;
    for (let i = a + 1; i < b; i++) {
      let dx = xs[i] - ax, dy = ys[i] - ay;
      if (len2 > 0) {
        const u = Math.max(0, Math.min(1, (dx * vx + dy * vy) / len2));
        dx -= u * vx; dy -= u * vy;
      }
      const d = dx * dx + dy * dy;
      if (d > wd) { wd = d; worst = i; }
    }
    if (worst >= 0) {
      keep[worst - from] = 1;
      stack.push(a, worst, worst, b);
    }
  }
  let count = 0;
  for (let i = 0; i < n; i++) count += keep[i];
  const out = new Uint32Array(count);
  for (let i = 0, k = 0; i < n; i++) if (keep[i]) out[k++] = from + i;
  return out;
}

/**
 * The level of detail for a scale: the simplification tolerance [m] as a
 * power of two near half a device pixel (0 = every point).
 */
export function lodTolerance(metresPerDevicePx) {
  const tol = metresPerDevicePx * 0.5;
  if (tol < 0.04) return 0;
  return 2 ** Math.round(Math.log2(tol));
}

/** The tile level for device pixels a metre: level z draws 2^z px a metre. */
export function tileLevel(devicePxPerMetre, minZ = -6, maxZ = 4) {
  const z = Math.ceil(Math.log2(Math.max(devicePxPerMetre, 1e-6)) - 0.35);
  return Math.max(minZ, Math.min(maxZ, z)) + 0;
}

/** Side of a tile [m] at level z. */
export function tileSize(z) {
  return 256 * 2 ** -z;
}

/** The tiles covering a frame rectangle at level z: [{x, y}] (y up). */
export function tilesFor(z, x0, y0, x1, y1) {
  const t = tileSize(z);
  const out = [];
  const tx0 = Math.floor(x0 / t), tx1 = Math.floor(x1 / t);
  const ty0 = Math.floor(y0 / t), ty1 = Math.floor(y1 / t);
  for (let y = ty1; y >= ty0; y--) for (let x = tx0; x <= tx1; x++) out.push({ x, y });
  return out;
}

/**
 * Width of the preview minus the current per current station [m]: the
 * preview's station nearest the same s.
 */
export function widthDifference(cur, prev) {
  const out = new Float64Array(cur.n);
  for (let i = 0; i < cur.n; i++) {
    const j = stationAtS(prev, cur.s[i]);
    out[i] = j < 0 ? 0 : 2 * (prev.half_width[j] - cur.half_width[i]);
  }
  return out;
}

/** Contiguous runs of equal non-zero codes: [{from, to, code}] (station indices, inclusive). */
export function runs(codes) {
  const out = [];
  let k = 0;
  const n = codes.length;
  while (k < n) {
    const c = codes[k];
    let j = k;
    while (j + 1 < n && codes[j + 1] === c) j++;
    if (c) out.push({ from: k, to: j, code: c });
    k = j + 1;
  }
  return out;
}

/** Radius from curvature, "straight" past 5 km. */
export function radiusText(curvature) {
  const r = Math.abs(curvature) > 2e-4 ? 1 / Math.abs(curvature) : Infinity;
  return Number.isFinite(r) ? `${r.toFixed(0)} m ${curvature > 0 ? 'L' : 'R'}` : 'straight';
}
