// The track drawn over the tiles, in the track frame. Polylines are
// Path2D objects cached per level of detail (Douglas-Peucker at about
// half a device pixel), so a frame is a few dozen stroke and fill calls
// whatever the zoom; labels are placed in screen space.

import { simplify, lodTolerance, runs, stationAtS, wrapS } from './geometry.js';
import { C } from './dom.js';

/** Overlays the user can toggle: key, label, legend colour, default. */
export const OVERLAYS = [
  { key: 'runoff', label: 'Run-off (gravel, paved)', colour: [C.gravel, C.paved], on: true },
  { key: 'kerbs', label: 'Kerbs (raised, flat)', colour: [C.raised, C.flat], on: true },
  { key: 'edges', label: 'Asphalt edges (left, right)', colour: [C.left, C.right], on: true },
  { key: 'centreline', label: 'Centreline', colour: ['#cfd3d8'], on: true },
  { key: 'pit', label: 'Pit lane', colour: [C.pit], on: true },
  { key: 'barriers', label: 'Barriers', colour: [C.barrier.wall, C.barrier.guard_rail, C.barrier.tyre_wall, C.barrier.catch_fence], on: true },
  { key: 'buildings', label: 'Buildings and stands', colour: [C.building, C.grandstand], on: true },
  { key: 'trees', label: 'Trees (zoomed in)', colour: ['#6eaa6e'], on: false },
  { key: 'lines', label: 'Start and sector lines', colour: [C.start, C.sector], on: true },
  { key: 'ticks', label: 'Distance ticks', colour: ['#cfd3d8'], on: true },
  { key: 'names', label: 'Corner names', colour: ['#cfd3d8'], on: true },
  { key: 'compare', label: 'Preview over current', colour: [C.left, C.right], on: true },
  { key: 'edits', label: 'Edits', colour: ['#f0f0f0'], on: true },
  { key: 'notes', label: 'Notes', colour: [C.note.open, C.note.answered, C.note.resolved], on: true },
  { key: 'findings', label: 'Findings (info, warn, fail)', colour: ['#7f9fc4', '#d9aa3c', '#e06a5f'], on: true },
];

/** A Path2D cached on the track per name and tolerance. */
function cached(t, name, tol, build) {
  if (!t._paths) t._paths = new Map();
  const key = `${name}@${tol}`;
  let p = t._paths.get(key);
  if (!p) {
    p = build();
    t._paths.set(key, p);
  }
  return p;
}

/** A closed polyline (the lap) simplified at tol. */
function loopPath(xs, ys, tol) {
  const p = new Path2D();
  const n = xs.length;
  if (!n) return p;
  const idx = tol > 0 ? simplify(xs, ys, tol) : null;
  const count = idx ? idx.length : n;
  for (let k = 0; k < count; k++) {
    const i = idx ? idx[k] : k;
    if (k === 0) p.moveTo(xs[i], ys[i]);
    else p.lineTo(xs[i], ys[i]);
  }
  p.closePath();
  return p;
}

/** Polygons between an inner and outer line over the runs of a code (code -> Path2D). */
function stripPaths(codes, ix, iy, ox, oy, tol) {
  const out = new Map();
  const step = Math.max(1, Math.floor(tol));
  for (const r of runs(codes)) {
    let p = out.get(r.code);
    if (!p) { p = new Path2D(); out.set(r.code, p); }
    const ids = [];
    for (let i = r.from; i < r.to; i += step) ids.push(i);
    ids.push(r.to);
    ids.forEach((i, k) => (k ? p.lineTo(ix[i], iy[i]) : p.moveTo(ix[i], iy[i])));
    for (let k = ids.length - 1; k >= 0; k--) p.lineTo(ox[ids[k]], oy[ids[k]]);
    p.closePath();
  }
  return out;
}

/** The middle lines of raised-kerb runs (for the red and white stripes), grouped by width. */
function stripeLines(codes, ix, iy, ox, oy, strip) {
  const out = new Map();
  for (const r of runs(codes)) {
    if (r.code !== 1) continue;
    let w = 0;
    for (let i = r.from; i <= r.to; i++) w += strip[i];
    w = Math.round((w / (r.to - r.from + 1)) * 10) / 10;
    let p = out.get(w);
    if (!p) { p = new Path2D(); out.set(w, p); }
    for (let i = r.from; i <= r.to; i++) {
      const x = (ix[i] + ox[i]) / 2, y = (iy[i] + oy[i]) / 2;
      if (i === r.from) p.moveTo(x, y); else p.lineTo(x, y);
    }
  }
  return out;
}

function pitPaths(pit) {
  const p = { centre: new Path2D(), edges: new Path2D() };
  if (!pit || !pit.x || !pit.x.length) return p;
  const n = pit.x.length;
  for (const sign of [1, -1]) {
    for (let i = 0; i < n; i++) {
      const x = pit.x[i] + sign * pit.half_width[i] * pit.left_x[i];
      const y = pit.y[i] + sign * pit.half_width[i] * pit.left_y[i];
      if (i === 0) p.edges.moveTo(x, y); else p.edges.lineTo(x, y);
    }
  }
  for (let i = 0; i < n; i++) (i ? p.centre.lineTo(pit.x[i], pit.y[i]) : p.centre.moveTo(pit.x[i], pit.y[i]));
  return p;
}

function polyPath(points, closed) {
  const p = new Path2D();
  points.forEach((q, k) => (k ? p.lineTo(q[0], q[1]) : p.moveTo(q[0], q[1])));
  if (closed) p.closePath();
  return p;
}

/** The track's lines, strips and scenery at the map's scale. */
export function drawTrack(ctx, map, t, show, opts = {}) {
  const tol = lodTolerance(1 / (map.scale * map.dpr));
  const px = (v) => map.px(v);
  ctx.lineJoin = 'round';
  ctx.lineCap = 'round';

  if (show.runoff) {
    const p = cached(t, 'runoffL', tol, () => stripPaths(t.runoff_left, t.klx, t.kly, t.olx, t.oly, tol));
    const q = cached(t, 'runoffR', tol, () => stripPaths(t.runoff_right, t.krx, t.kry, t.orx, t.ory, tol));
    for (const m of [p, q]) {
      for (const [code, path] of m) {
        const col = code === 1 ? C.gravel : C.paved;
        ctx.globalAlpha = code === 1 ? 0.38 : 0.3;
        ctx.fillStyle = col;
        ctx.fill(path);
        ctx.globalAlpha = 0.9;
        ctx.strokeStyle = col;
        ctx.lineWidth = px(1);
        ctx.stroke(path);
      }
    }
    ctx.globalAlpha = 1;
  }

  if (show.kerbs) {
    const p = cached(t, 'kerbL', tol, () => stripPaths(t.kerb_left, t.lex, t.ley, t.klx, t.kly, tol));
    const q = cached(t, 'kerbR', tol, () => stripPaths(t.kerb_right, t.rex, t.rey, t.krx, t.kry, tol));
    for (const m of [p, q]) {
      for (const [code, path] of m) {
        ctx.fillStyle = code === 1 ? C.raised : C.flat;
        ctx.fill(path);
        // Thin strips stay visible when zoomed out.
        ctx.strokeStyle = ctx.fillStyle;
        ctx.lineWidth = px(1.2);
        ctx.stroke(path);
      }
    }
    if (map.scale > 3) {
      const sl = cached(t, 'stripeL', 0, () => stripeLines(t.kerb_left, t.lex, t.ley, t.klx, t.kly, t.kerb_strip_left));
      const sr = cached(t, 'stripeR', 0, () => stripeLines(t.kerb_right, t.rex, t.rey, t.krx, t.kry, t.kerb_strip_right));
      ctx.strokeStyle = C.raisedStripe;
      ctx.setLineDash([1, 1]);
      ctx.lineCap = 'butt';
      for (const m of [sl, sr]) for (const [w, path] of m) { ctx.lineWidth = w * 0.98; ctx.stroke(path); }
      ctx.setLineDash([]);
      ctx.lineCap = 'round';
    }
  }

  if (show.pit && t.raw.pit) {
    const p = cached(t, 'pit', 0, () => pitPaths(t.raw.pit));
    ctx.strokeStyle = C.pit;
    ctx.lineWidth = px(1.2);
    ctx.setLineDash([px(6), px(4)]);
    ctx.stroke(p.edges);
    ctx.setLineDash([]);
    ctx.globalAlpha = 0.5;
    ctx.lineWidth = px(1);
    ctx.stroke(p.centre);
    ctx.globalAlpha = 1;
  }

  if (show.edges) {
    const style = opts.edgeStyle || 'solid';
    const l = cached(t, 'edgeL', tol, () => loopPath(t.lex, t.ley, tol));
    const r = cached(t, 'edgeR', tol, () => loopPath(t.rex, t.rey, tol));
    if (style === 'dim') {
      ctx.globalAlpha = 0.55;
      ctx.setLineDash([px(5), px(4)]);
    }
    ctx.lineWidth = px(opts.edgeWidth || 1.6);
    ctx.strokeStyle = C.left; ctx.stroke(l);
    ctx.strokeStyle = C.right; ctx.stroke(r);
    ctx.setLineDash([]);
    ctx.globalAlpha = 1;
  }

  if (show.centreline && !opts.edgesOnly) {
    const c = cached(t, 'centre', tol, () => loopPath(t.x, t.y, tol));
    ctx.strokeStyle = C.centre;
    ctx.lineWidth = px(1);
    ctx.stroke(c);
  }
}

/** Barriers, buildings and trees. */
export function drawScenery(ctx, map, t, show) {
  const px = (v) => map.px(v);
  const g = t.raw;
  if (show.barriers && g.barriers && g.barriers.length) {
    const byKind = cached(t, 'barriers', 0, () => {
      const m = new Map();
      for (const b of g.barriers) {
        if (!m.has(b.kind)) m.set(b.kind, new Path2D());
        m.get(b.kind).addPath(polyPath(b.points, false));
      }
      return m;
    });
    for (const [kind, path] of byKind) {
      ctx.strokeStyle = C.barrier[kind] || '#ddd';
      ctx.lineWidth = px(kind === 'wall' || kind === 'pit_wall' ? 2 : 1.5);
      if (kind === 'fence' || kind === 'catch_fence') ctx.setLineDash([px(4), px(3)]);
      ctx.stroke(path);
      ctx.setLineDash([]);
    }
  }
  if (show.buildings && g.buildings && g.buildings.length) {
    const p = cached(t, 'buildings', 0, () => {
      const blocks = new Path2D(), stands = new Path2D();
      for (const b of g.buildings) (b.kind === 'grandstand' ? stands : blocks).addPath(polyPath(b.footprint, true));
      return { blocks, stands };
    });
    ctx.lineWidth = px(1);
    ctx.fillStyle = 'rgba(185, 190, 197, 0.16)';
    ctx.strokeStyle = C.building;
    ctx.fill(p.blocks); ctx.stroke(p.blocks);
    ctx.fillStyle = 'rgba(159, 176, 240, 0.18)';
    ctx.strokeStyle = C.grandstand;
    ctx.fill(p.stands); ctx.stroke(p.stands);
  }
  if (show.trees && g.trees && g.trees.length && map.scale > 0.9) {
    const b = map.bounds(20);
    ctx.fillStyle = C.tree;
    ctx.beginPath();
    for (const tr of g.trees) {
      const [x, y, , r] = tr;
      if (x < b.x0 || x > b.x1 || y < b.y0 || y > b.y1) continue;
      ctx.moveTo(x + r, y);
      ctx.arc(x, y, Math.max(r, px(2)), 0, Math.PI * 2);
    }
    ctx.fill();
  }
}

/** A line across the track at station i, from the right edge to the left one, stretched by ext metres. */
function across(ctx, t, i, ext) {
  const lx = t.left_x[i], ly = t.left_y[i];
  ctx.moveTo(t.rex[i] - ext * lx, t.rey[i] - ext * ly);
  ctx.lineTo(t.lex[i] + ext * lx, t.ley[i] + ext * ly);
}

/** Start and sector lines (frame transform), then their labels, ticks and corner names (screen). */
export function drawLines(ctx, map, t, show) {
  const px = (v) => map.px(v);
  if (show.lines) {
    ctx.lineCap = 'butt';
    const sectors = (t.raw.sectors || []).filter((s) => s > 0.5);
    ctx.strokeStyle = C.sector;
    ctx.lineWidth = px(2);
    ctx.beginPath();
    for (const s of sectors) across(ctx, t, stationAtS(t, s), px(4));
    ctx.stroke();
    ctx.strokeStyle = C.start;
    ctx.lineWidth = px(3);
    ctx.beginPath();
    across(ctx, t, 0, px(6));
    ctx.stroke();
    ctx.lineCap = 'round';
  }
}

let monoFont = null;
function fontOf(size, sans = false) {
  if (!monoFont) {
    const cs = getComputedStyle(document.documentElement);
    monoFont = { mono: cs.getPropertyValue('--mono').trim() || 'monospace', sans: cs.getPropertyValue('--sans').trim() || 'sans-serif' };
  }
  return `${size}px ${sans ? monoFont.sans : monoFont.mono}`;
}

function halo(ctx, text, x, y, colour, align = 'center', size = 11, sans = false) {
  ctx.font = fontOf(size, sans);
  ctx.textAlign = align;
  ctx.textBaseline = 'middle';
  ctx.lineWidth = 3;
  ctx.lineJoin = 'round';
  ctx.strokeStyle = 'rgba(10, 12, 14, 0.85)';
  ctx.strokeText(text, x, y);
  ctx.fillStyle = colour;
  ctx.fillText(text, x, y);
}

/**
 * Labels in screen space: start, sectors, corner names, distance ticks, in
 * that order of rank; a label that would overlap one placed before it is
 * left out (zoomed out, the names win over the ticks).
 */
export function drawLabels(ctx, map, t, show) {
  const S = (x, y) => map.toScreen(x, y);
  const b = map.bounds(40);
  const inView = (x, y) => x >= b.x0 && x <= b.x1 && y >= b.y0 && y <= b.y1;
  const labels = []; // [text, x, y, colour, size, sans]
  if (show.lines) {
    const sectors = t.raw.sectors || [];
    sectors.forEach((s, k) => {
      const i = stationAtS(t, s);
      if (!inView(t.x[i], t.y[i])) return;
      const [x, y] = S(t.lex[i] + 6 / map.scale * t.left_x[i], t.ley[i] + 6 / map.scale * t.left_y[i]);
      labels.push([k === 0 ? 'S/F' : `S${k + 1}`, x, y - 8, k === 0 ? C.start : C.sector, 11, false]);
    });
  }
  if (show.names && t.names.length) {
    for (const nm of t.names) {
      const len = wrapS(nm.to - nm.from, t.length);
      const mid = wrapS(nm.from + len / 2, t.length);
      const i = stationAtS(t, mid);
      if (!inView(t.x[i], t.y[i])) continue;
      // The outside of the corner: right of a left-hander.
      let k = 0;
      for (let d = 0; d <= len; d += 2) k += t.curvature[stationAtS(t, nm.from + d)];
      const out = k > 0 ? -1 : 1;
      const off = t.half_width[i] + 8 + 22 / map.scale;
      const [x, y] = S(t.x[i] + out * off * t.left_x[i], t.y[i] + out * off * t.left_y[i]);
      labels.push([nm.name, x, y, '#f2f4f6', 12, true]);
    }
  }
  if (show.ticks) {
    const steps = [25, 50, 100, 200, 500, 1000];
    const step = steps.find((v) => v * map.scale >= 70) || 1000;
    ctx.strokeStyle = C.tick;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let s = step; s < t.length - step * 0.3; s += step) {
      const i = stationAtS(t, s);
      if (!inView(t.x[i], t.y[i])) continue;
      const [ax, ay] = S(t.rex[i], t.rey[i]);
      // Outwards on the right: screen y is flipped.
      const dx = -t.left_x[i], dy = t.left_y[i];
      ctx.moveTo(ax, ay);
      ctx.lineTo(ax + dx * 7, ay + dy * 7);
      labels.push([`${s}`, ax + dx * 18, ay + dy * 18, '#e8ebef', 10, false]);
    }
    ctx.stroke();
  }
  const placed = [];
  for (const [text, x, y, colour, size, sans] of labels) {
    ctx.font = fontOf(size, sans);
    const w = ctx.measureText(text).width + 6, hgt = size + 4;
    const box = [x - w / 2, y - hgt / 2, x + w / 2, y + hgt / 2];
    if (placed.some((p) => box[0] < p[2] && p[0] < box[2] && box[1] < p[3] && p[1] < box[3])) continue;
    placed.push(box);
    halo(ctx, text, x, y, colour, 'center', size, sans);
  }
}

/** A marker across the track at a station (the shared s cursor). */
export function drawCursor(ctx, map, t, i, colour = C.cursor) {
  if (i == null || i < 0 || i >= t.n) return;
  const [ax, ay] = map.toScreen(t.rex[i], t.rey[i]);
  const [bx, by] = map.toScreen(t.lex[i], t.ley[i]);
  const [cx, cy] = map.toScreen(t.x[i], t.y[i]);
  const ux = bx - ax, uy = by - ay, L = Math.hypot(ux, uy) || 1;
  const e = 10 / L;
  ctx.strokeStyle = 'rgba(10,12,14,0.8)';
  ctx.lineWidth = 4;
  ctx.beginPath();
  ctx.moveTo(ax - ux * e, ay - uy * e); ctx.lineTo(bx + ux * e, by + uy * e);
  ctx.stroke();
  ctx.strokeStyle = colour;
  ctx.lineWidth = 2;
  ctx.stroke();
  ctx.beginPath();
  ctx.arc(cx, cy, 3.5, 0, Math.PI * 2);
  ctx.fillStyle = colour;
  ctx.fill();
}

/** Note pins (screen space), coloured by status. */
export function drawNotes(ctx, map, notes, origin, selected) {
  for (const n of notes) {
    if (!n.at) continue;
    const [x, y] = map.toScreen(n.at[0] - origin[0], n.at[1] - origin[1]);
    if (x < -20 || y < -20 || x > map.w + 20 || y > map.h + 20) continue;
    const col = C.note[n.status] || C.note.open;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(x - 5, y - 9);
    ctx.arc(x, y - 13, 6.5, Math.PI * 0.8, Math.PI * 2.2);
    ctx.closePath();
    ctx.fillStyle = col;
    ctx.fill();
    ctx.lineWidth = n.id === selected ? 2.5 : 1;
    ctx.strokeStyle = n.id === selected ? '#ffffff' : 'rgba(10,12,14,0.9)';
    ctx.stroke();
  }
}

/** The note pin under a CSS px point, or null. */
export function noteAt(map, notes, origin, sx, sy) {
  let best = null, bd = 12;
  for (const n of notes) {
    if (!n.at) continue;
    const [x, y] = map.toScreen(n.at[0] - origin[0], n.at[1] - origin[1]);
    const d = Math.hypot(sx - x, sy - (y - 12));
    if (d < bd) { bd = d; best = n; }
  }
  return best;
}
