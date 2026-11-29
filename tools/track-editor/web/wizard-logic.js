const R = 6371008.8;
const DEG = Math.PI / 180;

export function projection(lat0, lon0) {
  const kx = R * DEG * Math.cos(lat0 * DEG);
  const ky = R * DEG;
  return {
    lat0, lon0,
    toXY: (lat, lon) => [(lon - lon0) * kx, (lat - lat0) * ky],
    toLatLon: (x, y) => [lat0 + y / ky, lon0 + x / kx],
  };
}

export function metres(a, b) {
  const lat = 0.5 * (a[0] + b[0]) * DEG;
  const dy = (b[0] - a[0]) * 111195;
  const dx = (b[1] - a[1]) * 111195 * Math.cos(lat);
  return Math.hypot(dx, dy);
}

export function polylineLength(points) {
  let s = 0;
  for (let i = 1; i < points.length; i++) s += metres(points[i - 1], points[i]);
  return s;
}

export function toggleWay(order, id) {
  return order.includes(id) ? order.filter((x) => x !== id) : [...order, id];
}

export function chainLap(ways, order) {
  const get = (id) => (ways instanceof Map ? ways.get(id) : ways[id]);
  const out = { legs: [], chained: true, breaks: [], closed: false, length: 0, points: [], reversed: 0, against: [], missing: [] };
  const list = [];
  const keys = [];
  for (const id of order) {
    const w = get(id);
    if (!w || !w.nodes || w.nodes.length < 2) out.missing.push(id);
    else { list.push(w); keys.push(id); }
  }
  if (out.missing.length) out.chained = false;
  if (!list.length) { out.chained = false; return out; }
  const first = (w, rev) => (rev ? w.nodes[w.nodes.length - 1] : w.nodes[0]);
  const last = (w, rev) => (rev ? w.nodes[0] : w.nodes[w.nodes.length - 1]);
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
    out.legs.push({ id: w.id, key: keys[k], reversed: rev, from: first(w, rev), to: last(w, rev) });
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

export function splitWays(ways) {
  const lines = ways.filter((w) => w.role !== 'area' && w.nodes && w.nodes.length >= 2 && w.nodes.length === w.points.length);
  const count = new Map();
  for (const w of lines) for (const n of new Set(w.nodes)) count.set(n, (count.get(n) || 0) + 1);
  const out = [];
  for (const w of lines) {
    const cuts = [0];
    for (let k = 1; k < w.nodes.length - 1; k++) if (count.get(w.nodes[k]) > 1) cuts.push(k);
    cuts.push(w.nodes.length - 1);
    const parts = cuts.length - 1;
    for (let p = 0; p < parts; p++) {
      const a = cuts[p], b = cuts[p + 1] + 1;
      out.push({
        ...w,
        key: parts > 1 ? `${w.id}/${p + 1}` : String(w.id),
        part: parts > 1 ? p + 1 : 0,
        parts,
        nodes: w.nodes.slice(a, b),
        points: w.points.slice(a, b),
        ...(w.xy ? { xy: w.xy.slice(a, b) } : {}),
      });
    }
  }
  return out;
}

export function piecesByWay(pieces) {
  const m = new Map();
  for (const p of pieces) {
    if (!m.has(p.id)) m.set(p.id, []);
    m.get(p.id).push(p);
  }
  return m;
}

export function legKeys(byWay, leg) {
  const list = byWay.get(leg.id) || [];
  if (!list.length) return [String(leg.id)];
  const ordered = leg.reversed ? [...list].reverse() : list;
  const head = (p) => (leg.reversed ? p.nodes[p.nodes.length - 1] : p.nodes[0]);
  const tail = (p) => (leg.reversed ? p.nodes[0] : p.nodes[p.nodes.length - 1]);
  let a = 0, b = ordered.length - 1;
  if (leg.from != null) { const i = ordered.findIndex((p) => head(p) === leg.from); if (i >= 0) a = i; }
  if (leg.to != null) { const i = ordered.findIndex((p, k) => k >= a && tail(p) === leg.to); if (i >= 0) b = i; }
  return ordered.slice(a, b + 1).map((p) => p.key);
}

export function candidateOrder(c, byWay = null) {
  const ways = c && c.ways ? c.ways : [];
  return byWay ? ways.flatMap((w) => legKeys(byWay, w)) : ways.map((w) => w.id);
}

export function normalizeOrder(order, pieces, byWay) {
  const keys = new Set(pieces.map((p) => p.key));
  return order.flatMap((k) => (keys.has(String(k)) ? [String(k)] : byWay.has(Number(k)) ? legKeys(byWay, { id: Number(k), reversed: false }) : [String(k)]));
}

export function recipeWays(legs) {
  const ids = [];
  for (const l of legs) if (ids[ids.length - 1] !== l.id) ids.push(l.id);
  if (ids.length > 1 && ids[0] === ids[ids.length - 1]) ids.pop();
  return ids;
}

export function lapRecipe(lap, ways, { startNode = null, start = null } = {}) {
  if (!lap || !lap.legs.length) return { error: 'no ways picked' };
  if (!lap.chained) return { error: `the ways do not join (at way ${lap.breaks.map((k) => lap.legs[k].id).join(', ')})` };
  if (!lap.closed) return { error: 'the lap is not closed: the last way must end where the first starts' };
  if (lap.against.length) return { error: `driven against one-way way ${lap.against.join(', ')}` };
  const get = (l) => { const k = l.key ?? l.id; return ways instanceof Map ? ways.get(k) : ways[k]; };
  const onLap = startNode != null && lap.legs.some((l) => get(l).nodes.includes(startNode));
  if (lap.reversed === 0) {
    const r = { mode: 'ways', ways: recipeWays(lap.legs) };
    if (start) r.start = start;
    else if (onLap) r.start_node = startNode;
    else return { error: 'place the start line (or tag a start/finish node)', ...r };
    return r;
  }
  const fwd = lap.legs.find((l) => !l.reversed && (!onLap || get(l).nodes.includes(startNode)));
  const leg = fwd || lap.legs.find((l) => !l.reversed);
  if (!leg) return { error: 'the lap runs against every way it uses: the importer drives ways from their first node' };
  const nodes = get(leg).nodes;
  const node = onLap && nodes.includes(startNode) && nodes.indexOf(startNode) < nodes.length - 1 ? startNode : nodes[nodes.length > 2 ? 1 : 0];
  const r = { mode: 'hint', start_node: node, hint: { via: recipeWays(lap.legs).map(String), avoid: [], pick: 'shortest' } };
  if (start) r.start = start;
  return r;
}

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

export function distanceToPolyline(pts, p) {
  if (pts.length === 1) return Math.hypot(p[0] - pts[0][0], p[1] - pts[0][1]);
  const r = nearestOnPolyline(pts, p, false);
  return r ? r.d : Infinity;
}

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

export function growBox([s, w, n, e], margin) {
  const dlat = margin / 111195;
  const dlon = margin / (111195 * Math.cos(0.5 * (s + n) * DEG));
  const r = (v) => Math.round(v * 1e5) / 1e5;
  return [r(s - dlat), r(w - dlon), r(n + dlat), r(e + dlon)];
}

export function lengthCheck(lengthM, expectedKm) {
  if (!(expectedKm > 0) || !(lengthM > 0)) return null;
  const diff = lengthM / (expectedKm * 1000) - 1;
  return { diff, ok: Math.abs(diff) <= 0.03 };
}

export function slug(name) {
  const s = String(name || '')
    .normalize('NFD').replace(/[̀-ͯ]/g, '')
    .toLowerCase().replace(/[^a-z0-9]+/g, '_').replace(/^_+|_+$/g, '').slice(0, 40);
  return /^[a-z]/.test(s) ? s : s ? `t_${s}`.slice(0, 40) : '';
}

export function validId(id) {
  return /^[a-z][a-z0-9_]{0,39}$/.test(id || '');
}

export function fmtBytes(b) {
  if (!Number.isFinite(b)) return '–';
  if (b <= 0) return '0 KB';
  if (b >= 1e9) return `${(b / 1e9).toFixed(2)} GB`;
  if (b >= 1e6) return `${(b / 1e6).toFixed(1)} MB`;
  return `${Math.max(1, Math.round(b / 1e3))} KB`;
}

export function hostsOf(files) {
  const m = new Map();
  for (const f of files || []) {
    if (!f.url || !/^(download|replace)$/.test(f.action || '')) continue;
    let host = f.url;
    try { host = new URL(f.url).host; } catch {  }
    const e = m.get(host) || { host, files: 0, bytes: 0 };
    e.files++; e.bytes += f.bytes || 0;
    m.set(host, e);
  }
  return [...m.values()];
}

export const PIT_MISSING = 'OpenStreetMap maps no pit lane here, and every library track needs one. After a preview build, draw it in the editor with the Pit lane tool (I): its centre from where it leaves the lap to where it rejoins it, and its width. Or choose none.';
