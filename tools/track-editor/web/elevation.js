// Height and bank edits along the lap (APE-424): the importer's maths
// (tools/track-import/src/elevation.rs) on a built track's stations, so the
// profiles can show an edit before it is built, and the helpers the tools
// use to place and move its points. Pure: no DOM, `node --test` covers it.
//
// An edit is points [E, N, value] in driving order; `what` height [m] or
// bank [deg, left edge up +]; `mode` set (the value there: a height in the
// terrain's datum, the build's z plus its frame origin's height) or shift
// (added to the measured). Between the points a monotone cubic through the
// offsets (value minus measured, or the shift), flat at the ends; beyond
// them the offset fades out over `blend` metres (quintic smoothstep).

import { sOfGrid, stationAtS, wrapS, cm } from './geometry.js';

export const DEFAULT_BLEND = 30;
export const BLEND_RANGE = [5, 1000];
export const VERGE_RANGE = [0, 200];
export const BANK_LIMIT = 35;
export const SHIFT_LIMIT = 30;
export const HEIGHT_RANGE = [-500, 6000];
export const MIN_SPACING = 2;
export const MAX_SPAN = 0.5;

/** Fritsch-Carlson slopes for a monotone cubic through (u, d); flat at the ends. */
export function slopes(u, d) {
  const n = u.length;
  const m = new Array(n).fill(0);
  for (let k = 1; k < n - 1; k++) {
    const h0 = u[k] - u[k - 1], h1 = u[k + 1] - u[k];
    const s0 = (d[k] - d[k - 1]) / h0, s1 = (d[k + 1] - d[k]) / h1;
    if (s0 * s1 > 0) {
      const w0 = 2 * h1 + h0, w1 = h1 + 2 * h0;
      m[k] = (w0 + w1) / (w0 / s0 + w1 / s1);
    }
  }
  return m;
}

/** 1 at 0, 0 from 1 on: one minus the quintic smoothstep. */
export function fade(t) {
  if (t <= 0) return 1;
  if (t >= 1) return 0;
  return 1 - t * t * t * (t * (6 * t - 15) + 10);
}

/** The offset at x [m from the first point along the lap], faded beyond the ends. */
export function offsetAt(u, d, m, blend, x) {
  const n = u.length;
  const last = u[n - 1];
  if (x <= 0) return d[0] * fade(-x / blend);
  if (x >= last) return d[n - 1] * fade((x - last) / blend);
  let k = 0;
  while (k < n - 2 && u[k + 1] <= x) k++;
  const h = u[k + 1] - u[k];
  const t = (x - u[k]) / h;
  const t2 = t * t, t3 = t2 * t;
  return (2 * t3 - 3 * t2 + 1) * d[k] + (t3 - 2 * t2 + t) * h * m[k] + (-2 * t3 + 3 * t2) * d[k + 1] + (t3 - t2) * h * m[k + 1];
}

/** A station series' value at s, straight between stations (closed lap). */
export function valueAt(t, v, s) {
  s = wrapS(s, t.length);
  const n = t.n;
  let lo = 0, hi = n - 1;
  if (s >= t.s[hi]) {
    const f = (s - t.s[hi]) / Math.max(1e-9, t.length - t.s[hi]);
    return v[hi] + f * (v[0] - v[hi]);
  }
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (t.s[mid] <= s) lo = mid; else hi = mid;
  }
  const f = (s - t.s[lo]) / Math.max(1e-9, t.s[hi] - t.s[lo]);
  return v[lo] + f * (v[hi] - v[lo]);
}

/**
 * Whether points at lap distances `ss` are in driving order, MIN_SPACING
 * apart, their stretch and blend short of the whole lap (as the importer
 * wants them).
 */
export function inOrder(ss, length, blend) {
  if (ss.some((v) => v == null)) return false;
  const u = ss.map((v) => wrapS(v - ss[0], length));
  for (let k = 1; k < u.length; k++) if (u[k] - u[k - 1] < MIN_SPACING) return false;
  return u[u.length - 1] <= MAX_SPAN * length && u[u.length - 1] + 2 * blend <= length - 1;
}

/** Each point's s on the track (null where the track cannot place it). */
export function pointS(t, edit) {
  return (edit.points || []).map((p) => sOfGrid(t, p));
}

/**
 * Applies one edit to `v` (per station of `t`: absolute height [m] or bank
 * [deg]) in place, as the importer does. Returns {ok, error, from, to,
 * points: [{s, before, after}], changed: count, lo, hi} (lo..hi: the s
 * range it touches, blend included).
 */
export function applyEdit(t, edit, v) {
  const L = t.length;
  const at = pointS(t, edit);
  if (!at.length) return { ok: false, error: 'no points' };
  if (at.some((x) => x == null)) return { ok: false, error: 'a point is off the track' };
  const u = at.map((a) => wrapS(a - at[0], L));
  for (let k = 1; k < u.length; k++) {
    if (u[k] - u[k - 1] < MIN_SPACING) return { ok: false, error: `points not in driving order ${MIN_SPACING} m apart (point ${k + 1})` };
  }
  const span = u[u.length - 1];
  const blend = Number.isFinite(edit.blend) ? edit.blend : DEFAULT_BLEND;
  if (span > MAX_SPAN * L || span + 2 * blend > L - 1) return { ok: false, error: 'from its first point to its last is over half the lap: points out of driving order?' };
  const before = at.map((x) => valueAt(t, v, x));
  const d = edit.points.map((p, k) => (edit.mode === 'shift' ? p[2] : p[2] - before[k]));
  const m = slopes(u, d);
  let changed = 0;
  for (let j = 0; j < t.n; j++) {
    let x = wrapS(t.s[j] - at[0], L);
    if (x > span + blend) {
      x -= L;
      if (x < -blend) continue;
    }
    const off = offsetAt(u, d, m, blend, x);
    if (off !== 0) { v[j] += off; changed++; }
  }
  return {
    ok: true, from: at[0], to: at[at.length - 1], changed,
    lo: wrapS(at[0] - blend, L), hi: wrapS(at[at.length - 1] + blend, L),
    points: at.map((s, k) => ({ s, before: before[k], after: valueAt(t, v, s) })),
  };
}

/**
 * A build's height (track frame [m]) and bank [deg] per station with the
 * enabled elevation edits applied in order, and each edit's outcome by id.
 * `edits`: the elevation list. Heights go through the datum (the frame's
 * origin height) as `set` values are in it.
 */
export function edited(t, edits) {
  const z0 = t.origin[2] || 0;
  const z = Float64Array.from(t.z, (v) => v + z0);
  const bank = Float64Array.from(t.bank_deg);
  const results = new Map();
  for (const e of edits || []) {
    if (e.enabled === false) continue;
    results.set(e.id, applyEdit(t, e, e.what === 'bank' ? bank : z));
  }
  for (let i = 0; i < t.n; i++) z[i] -= z0;
  return { z, bank, results };
}

/** The grid point [E, N] (cm) of the lap's centre at s. */
export function gridAtS(t, s) {
  s = wrapS(s, t.length);
  const i = stationAtS(t, s);
  const j = (i + 1) % t.n;
  const ds = wrapS(t.s[j] - t.s[i], t.length) || 1;
  const f = Math.max(-1, Math.min(1, (s - t.s[i]) / ds));
  const x = t.x[i] + f * (t.x[j] - t.x[i]), y = t.y[i] + f * (t.y[j] - t.y[i]);
  return [cm(t.origin[0] + x), cm(t.origin[1] + y)];
}

/** A point's value rounded as the file keeps it (mm for heights, 0.01 deg for banks). */
export function roundValue(what, v) {
  return what === 'bank' ? Math.round(v * 100) / 100 : Math.round(v * 1000) / 1000;
}

/**
 * Where a new point at s goes in an edit's points (driving order from its
 * first point): the index to insert at.
 */
export function insertIndex(t, edit, s) {
  const at = pointS(t, edit);
  if (!at.length || at[0] == null) return 0;
  const L = t.length;
  const span = wrapS(at[at.length - 1] - at[0], L);
  const x = wrapS(s - at[0], L);
  // Before the first (closer behind it than ahead of the last): first.
  if (x > span && L - x < x - span) return 0;
  let k = 1;
  while (k < at.length && wrapS(at[k] - at[0], L) < x) k++;
  return k;
}

/** The value a point at s would take to leave the profile `v` (absolute) as it is. */
export function neutralValue(edit, vAbs) {
  return edit.mode === 'shift' ? 0 : vAbs;
}

/** Problems the server would refuse (as ElevationEdit::check). */
export function problems(e) {
  const out = [];
  const id = e.id;
  if (!Array.isArray(e.points) || !e.points.length) { out.push(`elevation ${id}: needs one or more points`); return out; }
  if (e.points.some((p) => !Array.isArray(p) || p.length !== 3 || p.some((v) => !Number.isFinite(v)))) out.push(`elevation ${id}: points must be numbers [E, N, value]`);
  if (e.what !== 'height' && e.what !== 'bank') out.push(`elevation ${id}: what is height or bank`);
  if (e.mode !== 'set' && e.mode !== 'shift') out.push(`elevation ${id}: mode is set or shift`);
  const [lo, hi] = e.what === 'bank' ? [-BANK_LIMIT, BANK_LIMIT] : e.mode === 'shift' ? [-SHIFT_LIMIT, SHIFT_LIMIT] : HEIGHT_RANGE;
  const bad = e.points.find((p) => Array.isArray(p) && !(p[2] >= lo && p[2] <= hi));
  if (bad) out.push(`elevation ${id}: ${bad[2]} is outside ${lo} .. ${hi} ${e.what === 'bank' ? 'deg' : 'm'}`);
  if (e.blend != null && !(e.blend >= BLEND_RANGE[0] && e.blend <= BLEND_RANGE[1])) out.push(`elevation ${id}: blend must be ${BLEND_RANGE[0]} .. ${BLEND_RANGE[1]} m`);
  if (e.verge != null && !(e.verge >= VERGE_RANGE[0] && e.verge <= VERGE_RANGE[1])) out.push(`elevation ${id}: verge must be ${VERGE_RANGE[0]} .. ${VERGE_RANGE[1]} m`);
  return out;
}
