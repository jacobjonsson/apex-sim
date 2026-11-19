// Pure logic for the findings list and the cross-section chart (APE-412):
// no DOM, so `node --test` covers it.

export const SEVERITIES = ['info', 'warn', 'fail'];
export const SEVERITY_RANK = { info: 1, warn: 2, fail: 3 };

/** s inside a stretch from..to of a closed lap (to below from: across the line). */
export function inStretch(s, from, to) {
  return to >= from ? s >= from && s <= to : s >= from || s <= to;
}

/** The middle of a stretch along a lap of `length`. */
export function stretchMiddle(from, to, length) {
  const span = to >= from ? to - from : to + length - from;
  const m = from + span / 2;
  return length > 0 && m >= length ? m - length : m;
}

/**
 * Findings filtered and sorted by s: `kinds` a Set of kinds to keep (null:
 * all), `minSeverity` 'info' | 'warn' | 'fail'.
 */
export function filterFindings(list, { kinds = null, minSeverity = 'info' } = {}) {
  const min = SEVERITY_RANK[minSeverity] || 1;
  return (list || [])
    .filter((f) => (!kinds || kinds.has(f.kind)) && (SEVERITY_RANK[f.severity] || 0) >= min)
    .sort((a, b) => a.s_from - b.s_from || (SEVERITY_RANK[b.severity] || 0) - (SEVERITY_RANK[a.severity] || 0));
}

/** Counts by kind and by severity. */
export function countFindings(list) {
  const kinds = {}, severity = { info: 0, warn: 0, fail: 0 };
  for (const f of list || []) {
    kinds[f.kind] = (kinds[f.kind] || 0) + 1;
    severity[f.severity] = (severity[f.severity] || 0) + 1;
  }
  return { kinds, severity };
}

/**
 * Per station of a track (its s column), the worst severity of the
 * findings over it: 0 none, 1 info, 2 warn, 3 fail (the profiles' band).
 */
export function severityBand(s, length, list) {
  const out = new Uint8Array(s.length);
  for (const f of list || []) {
    const rank = SEVERITY_RANK[f.severity] || 0;
    for (let i = 0; i < s.length; i++) {
      if (rank > out[i] && inStretch(s[i], f.s_from, f.s_to)) out[i] = rank;
    }
  }
  return out;
}

/** The text a note made from a finding carries: title and body. */
export function findingNote(f) {
  const where = `s ${Math.round(f.s_from)}–${Math.round(f.s_to)}${f.side ? ` ${f.side}` : ''}`;
  const title = `${f.kind.replace(/_/g, ' ')} at ${where}`;
  return { title: title.slice(0, 80), text: `${title}\n${f.message} (finding ${f.id}, ${f.severity}, value ${f.value})` };
}

// ---------------------------------------------------------------- section

/** Material fill colours for the built surface (the map's where they match). */
export const MATERIAL_COLOURS = {
  asphalt: '#4b4f55',
  line: '#e8e8e8',
  kerb: '#d4473d',
  verge: '#5f8f58',
  gravel: '#b59b67',
  runoff: '#8d97a3',
  terrain: '#3f6b3a',
};

/** Runs of one material: [{ material, from, to }] as sample indices (inclusive). */
export function materialRuns(material) {
  const out = [];
  for (let i = 0; i < (material || []).length; i++) {
    const m = material[i];
    const last = out[out.length - 1];
    if (last && last.material === m) last.to = i;
    else out.push({ material: m, from: i, to: i });
  }
  return out;
}

/**
 * The height range to draw a section over: the built surface and the
 * ground model (the surface model only where it is within `reach` of them,
 * so trees and stands do not squash the road), with a margin; at least
 * `minSpan` metres tall.
 */
export function heightRange(sec, { reach = 3, minSpan = 2 } = {}) {
  let lo = Infinity, hi = -Infinity;
  const take = (v) => { if (v != null && Number.isFinite(v)) { if (v < lo) lo = v; if (v > hi) hi = v; } };
  for (const v of sec.surface || []) take(v);
  for (const v of sec.dtm || []) take(v);
  if (!Number.isFinite(lo)) return [0, minSpan];
  const base = [lo, hi];
  for (const v of sec.dsm || []) if (v != null && v <= base[1] + reach) take(v);
  for (const b of sec.barriers || []) {
    const z = surfaceAt(sec, b.offset);
    if (z != null) take(z + b.height);
  }
  let span = hi - lo;
  if (span < minSpan) { const mid = (lo + hi) / 2; lo = mid - minSpan / 2; hi = mid + minSpan / 2; span = minSpan; }
  return [lo - 0.08 * span, hi + 0.12 * span];
}

/** The built surface's height at an offset (linear between samples), or null. */
export function surfaceAt(sec, offset) {
  const k = (offset - sec.from) / sec.step;
  const n = (sec.surface || []).length;
  if (!(k >= 0 && k <= n - 1)) return null;
  const i = Math.min(n - 2, Math.floor(k));
  if (i < 0) return sec.surface[0];
  const t = k - i;
  return sec.surface[i] * (1 - t) + sec.surface[i + 1] * t;
}

/** Sample index nearest an offset, clamped. */
export function sampleAt(sec, offset) {
  const n = (sec.surface || []).length;
  return Math.max(0, Math.min(n - 1, Math.round((offset - sec.from) / sec.step)));
}

/** The next s stepping `ds` along a lap of `length` (wrapping). */
export function stepS(s, ds, length) {
  const v = s + ds;
  return length > 0 ? ((v % length) + length) % length : v;
}
