export const SPEED_STOPS = [
  [0, [91, 127, 184]],
  [0.5, [217, 170, 60]],
  [1, [224, 106, 95]],
];
export const BINS = 16;

export function speedRange(kmh) {
  const v = kmh.filter((x) => Number.isFinite(x)).sort((a, b) => a - b);
  if (!v.length) return [0, 1];
  const at = (q) => v[Math.min(v.length - 1, Math.max(0, Math.round(q * (v.length - 1))))];
  const lo = at(0.05), hi = at(0.95);
  return hi > lo ? [lo, hi] : [lo, lo + 1];
}

export function rampColour(f) {
  const x = Math.min(1, Math.max(0, Number.isFinite(f) ? f : 0));
  let k = 0;
  while (k < SPEED_STOPS.length - 2 && x > SPEED_STOPS[k + 1][0]) k++;
  const [a, ca] = SPEED_STOPS[k], [b, cb] = SPEED_STOPS[k + 1];
  const t = (x - a) / (b - a);
  const c = ca.map((v, i) => Math.round(v + t * (cb[i] - v)));
  return `rgb(${c[0]}, ${c[1]}, ${c[2]})`;
}

export function speedBin(kmh, range) {
  const f = (kmh - range[0]) / (range[1] - range[0]);
  return Math.min(BINS - 1, Math.max(0, Math.floor((Number.isFinite(f) ? f : 0) * BINS)));
}

export function segmentsByBin(points, range) {
  const bins = Array.from({ length: BINS }, () => []);
  const { x, y, kmh, near } = points;
  for (let i = 1; i < x.length; i++) {
    if (near && (!near[i] || !near[i - 1])) continue;
    bins[speedBin(0.5 * (kmh[i] + kmh[i - 1]), range)].push(i);
  }
  return bins;
}

export function clock(secs) {
  if (!Number.isFinite(secs)) return '--:--.---';
  const m = Math.floor(secs / 60);
  return `${m}:${(secs - 60 * m).toFixed(3).padStart(6, '0')}`;
}

export function bestLap(rec) {
  return (rec.laps || []).find((l) => l.best) || null;
}

export function deltas(lap, robot) {
  if (!lap || !robot) return null;
  return {
    lap: lap.time - robot.time,
    sectors: lap.sectors.map((s, k) => (s == null || robot.sectors[k] == null ? null : s - robot.sectors[k])),
  };
}

export function profileRows(rec, t) {
  if (!rec || !rec.stations || !t || rec.build !== t.build) return [];
  const st = rec.stations;
  const rows = [];
  const label = st.lap ? `lap ${st.lap}` : 'every fix';
  if (st.z && st.z.length === t.n) {
    rows.push({ key: 'rec_z', label: `Recorded height (${label})`, unit: 'm', data: Float64Array.from(st.z), base: t.z, baseLabel: 'built', d: 2 });
  }
  if (st.kmh && st.kmh.length === t.n) {
    rows.push({ key: 'rec_v', label: `Recorded speed (${label})`, unit: 'km/h', data: Float64Array.from(st.kmh), d: 0 });
  }
  return rows;
}
