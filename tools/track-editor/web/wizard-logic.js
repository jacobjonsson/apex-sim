// The import wizard's pure logic (APE-417): a local projection for the
// lap map, chaining the ways picked into a lap (oriented, joined, closed,
// its length), what the recipe says about the lap, the start line on it,
// and the recipe's box. No DOM: tested in test/wizard.test.mjs.

const R = 6371008.8; // mean Earth radius [m]
const DEG = Math.PI / 180;

/**
 * An equirectangular projection about (lat0, lon0): metres east (x) and
 * north (y). Good to well under a metre over a circuit's few kilometres.
 */
export function projection(lat0, lon0) {
  const kx = R * DEG * Math.cos(lat0 * DEG);
  const ky = R * DEG;
  return {
    lat0, lon0,
    toXY: (lat, lon) => [(lon - lon0) * kx, (lat - lat0) * ky],
    toLatLon: (x, y) => [lat0 + y / ky, lon0 + x / kx],
  };
}

/** Distance [m] between two [lat, lon] points (as the importer's lap module). */
export function metres(a, b) {
  const lat = 0.5 * (a[0] + b[0]) * DEG;
  const dy = (b[0] - a[0]) * 111195;
  const dx = (b[1] - a[1]) * 111195 * Math.cos(lat);
  return Math.hypot(dx, dy);
}

/** Length [m] of a [lat, lon] polyline. */
export function polylineLength(points) {
  let s = 0;
  for (let i = 1; i < points.length; i++) s += metres(points[i - 1], points[i]);
  return s;
}

/** Adds a way to the end of the lap, or takes it out if it is in. */
export function toggleWay(order, id) {
  return order.includes(id) ? order.filter((x) => x !== id) : [...order, id];
}

/**
 * The ways picked, in driving order, as a lap. `ways` is a map (or object)
 * id -> {id, name, nodes, points, oneway}. Each way is driven from the node
 * the one before ended at: forwards when it starts there, backwards when it
 * ends there (not for a one-way way). The first way's direction is the one
 * that meets the second.
 *
 * Returns { legs: [{id, reversed}], chained, breaks: [k: leg k does not
 * start where k-1 ends], closed, length [m], points [[lat, lon]] (the
 * closing point not repeated), reversed: count, against: [ids driven
 * against oneway], missing: [ids not in ways] }.
 */
export function chainLap(ways, order) {
  const get = (id) => (ways instanceof Map ? ways.get(id) : ways[id]);
  const out = { legs: [], chained: true, breaks: [], closed: false, length: 0, points: [], reversed: 0, against: [], missing: [] };
  const list = [];
  for (const id of order) {
    const w = get(id);
    if (!w || !w.nodes || w.nodes.length < 2) out.missing.push(id);
    else list.push(w);
  }
  if (out.missing.length) out.chained = false;
  if (!list.length) { out.chained = false; return out; }
  const first = (w, rev) => (rev ? w.nodes[w.nodes.length - 1] : w.nodes[0]);
  const last = (w, rev) => (rev ? w.nodes[0] : w.nodes[w.nodes.length - 1]);
  // The first way: the direction that meets the second (forward if neither).
  let rev0 = false;
  if (list.length > 1) {
    const b = list[1];
    const ends = [b.nodes[0], b.nodes[b.nodes.length - 1]];
    const w = list[0];
    if (!ends.includes(last(w, false)) && ends.includes(last(w, true))) rev0 = true;
  }
  let rev = rev0;
  for (let k = 0; k < list.length; k++) {
    const w = list[k];
    if (k > 0) {
      const at = last(list[k - 1], out.legs[k - 1].reversed);
      if (w.nodes[0] === at) rev = false;
      else if (w.nodes[w.nodes.length - 1] === at) rev = true;
      else { rev = false; out.chained = false; out.breaks.push(k); }
    }
    if (rev) {
      out.reversed++;
      if (w.oneway) out.against.push(w.id);
    }
    out.legs.push({ id: w.id, reversed: rev });
    const pts = rev ? [...w.points].reverse() : w.points;
    const closedWay = w.nodes.length > 2 && w.nodes[0] === w.nodes[w.nodes.length - 1];
    if (list.length === 1 && closedWay) out.points.push(...pts.slice(0, -1));
    else out.points.push(...(k === 0 ? pts : pts.slice(1)));
  }
  const l0 = out.legs[0], ln = out.legs[out.legs.length - 1];
  out.closed = out.chained && first(list[0], l0.reversed) === last(list[list.length - 1], ln.reversed);
  if (out.closed && list.length > 1) out.points.pop();
  if (out.points.length > 1) out.length = polylineLength(out.closed ? [...out.points, out.points[0]] : out.points);
  return out;
}

/** The legs of a server candidate ({ways: [{id, reversed}]}) as an order. */
export function candidateOrder(c) {
  return (c && c.ways ? c.ways : []).map((w) => w.id);
}

/**
 * What the recipe says about a closed lap: `ways` in order when every way
 * is driven forwards (the importer's `osm::chain` needs that), else the
 * start node on the first forward leg and a layout hint through every way
 * (its shortest such loop is this one). `startNode`: a tagged start/finish
 * node, `start`: a [lat, lon] placed by hand (either may be null).
 * Returns {mode, ways?, start_node?, hint?, start?} or {error}.
 */
export function lapRecipe(lap, ways, { startNode = null, start = null } = {}) {
  if (!lap || !lap.legs.length) return { error: 'no ways picked' };
  if (!lap.chained) return { error: `the ways do not join (at way ${lap.breaks.map((k) => lap.legs[k].id).join(', ')})` };
  if (!lap.closed) return { error: 'the lap is not closed: the last way must end where the first starts' };
  if (lap.against.length) return { error: `driven against one-way way ${lap.against.join(', ')}` };
  const get = (id) => (ways instanceof Map ? ways.get(id) : ways[id]);
  const onLap = startNode != null && lap.legs.some((l) => get(l.id).nodes.includes(startNode));
  if (lap.reversed === 0) {
    const r = { mode: 'ways', ways: lap.legs.map((l) => l.id) };
    if (start) r.start = start;
    else if (onLap) r.start_node = startNode;
    else return { error: 'place the start line (or tag a start/finish node)', ...r };
    return r;
  }
  // Some way runs backwards: from a node on a forward leg, the shortest
  // loop through every way.
  const fwd = lap.legs.find((l) => !l.reversed && (!onLap || get(l.id).nodes.includes(startNode)));
  const leg = fwd || lap.legs.find((l) => !l.reversed);
  if (!leg) return { error: 'the lap runs against every way it uses: the importer drives ways from their first node' };
  const nodes = get(leg.id).nodes;
  const node = onLap && nodes.includes(startNode) && nodes.indexOf(startNode) < nodes.length - 1 ? startNode : nodes[nodes.length > 2 ? 1 : 0];
  const r = { mode: 'hint', start_node: node, hint: { via: lap.legs.map((l) => String(l.id)), avoid: [], pick: 'shortest' } };
  if (start) r.start = start;
  return r;
}

/**
 * The point of a polyline ([[x, y]], closed when `closed`) nearest p:
 * {i (segment), t, point, d (distance), s (along it from its start)}.
 */
export function nearestOnPolyline(pts, p, closed = true) {
  let best = null, s0 = 0;
  const n = pts.length;
  const segs = closed ? n : n - 1;
  for (let i = 0; i < segs; i++) {
    const a = pts[i], b = pts[(i + 1) % n];
    const dx = b[0] - a[0], dy = b[1] - a[1];
    const len2 = dx * dx + dy * dy;
    const t = len2 > 0 ? Math.max(0, Math.min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2)) : 0;
    const q = [a[0] + t * dx, a[1] + t * dy];
    const d = Math.hypot(p[0] - q[0], p[1] - q[1]);
    if (!best || d < best.d) best = { i, t, point: q, d, s: s0 + t * Math.sqrt(len2) };
    s0 += Math.sqrt(len2);
  }
  return best;
}

/** Distance from p to a polyline [[x, y]] (open). */
export function distanceToPolyline(pts, p) {
  if (pts.length === 1) return Math.hypot(p[0] - pts[0][0], p[1] - pts[0][1]);
  const r = nearestOnPolyline(pts, p, false);
  return r ? r.d : Infinity;
}

/**
 * The recipe's box round the lap's [lat, lon] points with `margin` metres
 * more on each side, rounded out to 1e-4 degrees: [south, west, north, east].
 */
export function bboxAround(points, margin = 150) {
  let s = Infinity, w = Infinity, n = -Infinity, e = -Infinity;
  for (const [lat, lon] of points) {
    s = Math.min(s, lat); n = Math.max(n, lat); w = Math.min(w, lon); e = Math.max(e, lon);
  }
  if (!Number.isFinite(s)) return null;
  const dlat = margin / 111195;
  const dlon = margin / (111195 * Math.cos(0.5 * (s + n) * DEG));
  const down = (v) => Math.floor(v * 1e4) / 1e4;
  const up = (v) => Math.ceil(v * 1e4) / 1e4;
  return [down(s - dlat), down(w - dlon), up(n + dlat), up(e + dlon)];
}

/** A Nominatim box grown by `margin` metres each side (for the raceways query). */
export function growBox([s, w, n, e], margin) {
  const dlat = margin / 111195;
  const dlon = margin / (111195 * Math.cos(0.5 * (s + n) * DEG));
  const r = (v) => Math.round(v * 1e5) / 1e5;
  return [r(s - dlat), r(w - dlon), r(n + dlat), r(e + dlon)];
}

/** How the lap's length compares with the one expected [km]: {diff (fraction), ok (within 3 %)}. */
export function lengthCheck(lengthM, expectedKm) {
  if (!(expectedKm > 0) || !(lengthM > 0)) return null;
  const diff = lengthM / (expectedKm * 1000) - 1;
  return { diff, ok: Math.abs(diff) <= 0.03 };
}

/** A recipe id from a name: lower case, digits and _ ("Brands Hatch GP" -> "brands_hatch_gp"). */
export function slug(name) {
  const s = String(name || '')
    .normalize('NFD').replace(/[̀-ͯ]/g, '')
    .toLowerCase().replace(/[^a-z0-9]+/g, '_').replace(/^_+|_+$/g, '').slice(0, 40);
  return /^[a-z]/.test(s) ? s : s ? `t_${s}`.slice(0, 40) : '';
}

/** Whether an id is one a recipe can take. */
export function validId(id) {
  return /^[a-z][a-z0-9_]{0,39}$/.test(id || '');
}

/** "85.3 MB". */
export function fmtBytes(b) {
  if (!Number.isFinite(b)) return '–';
  if (b <= 0) return '0 KB'; // nothing (not "1 KB")
  if (b >= 1e9) return `${(b / 1e9).toFixed(2)} GB`;
  if (b >= 1e6) return `${(b / 1e6).toFixed(1)} MB`;
  return `${Math.max(1, Math.round(b / 1e3))} KB`;
}

/** The hosts a plan downloads from, with their files' estimated bytes. */
export function hostsOf(files) {
  const m = new Map();
  for (const f of files || []) {
    if (!f.url || !/^(download|replace)$/.test(f.action || '')) continue;
    let host = f.url;
    try { host = new URL(f.url).host; } catch { /* keep the text */ }
    const e = m.get(host) || { host, files: 0, bytes: 0 };
    e.files++; e.bytes += f.bytes || 0;
    m.set(host, e);
  }
  return [...m.values()];
}
