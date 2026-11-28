export const SEVERITIES = ['info', 'warn', 'fail'];
export const SEVERITY_RANK = { info: 1, warn: 2, fail: 3 };

export function inStretch(s, from, to) {
  return to >= from ? s >= from && s <= to : s >= from || s <= to;
}

export function stretchMiddle(from, to, length) {
  const span = to >= from ? to - from : to + length - from;
  const m = from + span / 2;
  return length > 0 && m >= length ? m - length : m;
}

export function filterFindings(list, { kinds = null, minSeverity = 'info' } = {}) {
  const min = SEVERITY_RANK[minSeverity] || 1;
  return (list || [])
    .filter((f) => (!kinds || kinds.has(f.kind)) && (SEVERITY_RANK[f.severity] || 0) >= min)
    .sort((a, b) => a.s_from - b.s_from || (SEVERITY_RANK[b.severity] || 0) - (SEVERITY_RANK[a.severity] || 0));
}

export function countFindings(list) {
  const kinds = {}, severity = { info: 0, warn: 0, fail: 0 };
  for (const f of list || []) {
    kinds[f.kind] = (kinds[f.kind] || 0) + 1;
    severity[f.severity] = (severity[f.severity] || 0) + 1;
  }
  return { kinds, severity };
}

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

export function findingNote(f) {
  const where = `s ${Math.round(f.s_from)}–${Math.round(f.s_to)}${f.side ? ` ${f.side}` : ''}`;
  const title = `${f.kind.replace(/_/g, ' ')} at ${where}`;
  return { title: title.slice(0, 80), text: `${title}\n${f.message} (finding ${f.id}, ${f.severity}, value ${f.value})` };
}

export const MATERIAL_COLOURS = {
  asphalt: '#4b4f55',
  line: '#e8e8e8',
  kerb: '#d4473d',
  verge: '#5f8f58',
  gravel: '#b59b67',
  runoff: '#8d97a3',
  terrain: '#3f6b3a',
};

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

export function heightRange(sec, { reach = 3, minSpan = 2 } = {}) {
  let lo = Infinity, hi = -Infinity;
  const take = (v) => { if (v != null && Number.isFinite(v)) { if (v < lo) lo = v; if (v > hi) hi = v; } };
  for (const v of sec.surface || []) take(v);
  for (const v of sec.dtm || []) take(v);
  for (const v of sec.dtm_edited || []) take(v);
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

export function surfaceAt(sec, offset) {
  const k = (offset - sec.from) / sec.step;
  const n = (sec.surface || []).length;
  if (!(k >= 0 && k <= n - 1)) return null;
  const i = Math.min(n - 2, Math.floor(k));
  if (i < 0) return sec.surface[0];
  const t = k - i;
  return sec.surface[i] * (1 - t) + sec.surface[i + 1] * t;
}

export function sampleAt(sec, offset) {
  const n = (sec.surface || []).length;
  return Math.max(0, Math.min(n - 1, Math.round((offset - sec.from) / sec.step)));
}

export function stepS(s, ds, length) {
  const v = s + ds;
  return length > 0 ? ((v % length) + length) % length : v;
}
