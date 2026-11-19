// Build tab: preview build (saves first), robot laps on the preview,
// apply behind a confirmation; the running job's live log and the last
// results (edits applied or not, checks, length and width before -> after).

import { h, fill, num } from '../dom.js';

export function buildPanel(app, el) {
  let logEl = null;
  const render = () => draw();

  function kv(obj) {
    if (obj == null) return h('p', { class: 'muted' }, '–');
    if (typeof obj !== 'object') return h('p', { class: 'mono' }, String(obj));
    const rows = [];
    const walk = (o, prefix) => {
      for (const [k, v] of Object.entries(o)) {
        if (v && typeof v === 'object' && !Array.isArray(v)) walk(v, `${prefix}${k}.`);
        else rows.push(h('tr', null, h('td', null, `${prefix}${k}`), h('td', { class: 'mono' }, Array.isArray(v) ? v.map((x) => (typeof x === 'object' ? JSON.stringify(x) : (typeof x === 'number' ? fmtNum(x) : x))).join(', ') : typeof v === 'number' ? fmtNum(v) : String(v))));
      }
    };
    walk(obj, '');
    return h('table', { class: 'kv' }, rows);
  }

  const fmtNum = (v) => (Number.isInteger(v) ? String(v) : v.toFixed(3));

  function lapTimes(r) {
    const laps = Array.isArray(r.laps) ? r.laps : Array.isArray(r.times) ? r.times : null;
    if (!laps) return null;
    const time = (s) => (typeof s === 'number' ? `${Math.floor(s / 60)}:${(s % 60).toFixed(3).padStart(6, '0')}` : String(s));
    return h('table', { class: 'kv' },
      h('tr', null, h('th', null, 'Lap'), h('th', { class: 'num' }, 'Time'), h('th', { class: 'num' }, 'Offs')),
      laps.map((l, k) => {
        const o = typeof l === 'object' ? l : { time: l };
        return h('tr', null, h('td', null, `${o.lap ?? k + 1}`), h('td', { class: 'num mono' }, time(o.time ?? o.lap_time ?? o.t)), h('td', { class: 'num mono' }, `${o.offs ?? o.off ?? ''}`));
      }));
  }

  function buildSummary(r) {
    if (!r) return null;
    const before = app.geo.current, after = app.geo.preview;
    const width = (t) => {
      if (!t) return null;
      let a = Infinity, b = -Infinity;
      for (let i = 0; i < t.n; i++) { const w = 2 * t.half_width[i]; a = Math.min(a, w); b = Math.max(b, w); }
      return [a, b];
    };
    const wb = width(before), wa = r.width || width(after);
    const counts = { applied: 0, skipped: 0, failed: 0 };
    for (const e of r.edits || []) counts[e.status] = (counts[e.status] || 0) + 1;
    return [
      h('div', { class: 'summary-grid' },
        h('span', { class: 'k' }, 'Result'), h('span', { class: r.ok === false ? 'st-fail' : 'st-ok' }, r.ok === false ? 'failed' : 'ok'),
        h('span', { class: 'k' }, 'Length'), h('span', { class: 'mono' }, `${before ? num(before.length, 2) : '–'} → ${num(r.length ?? (after && after.length), 2)} m`),
        h('span', { class: 'k' }, 'Stations'), h('span', { class: 'mono' }, `${before ? before.n : '–'} → ${r.stations ?? (after ? after.n : '–')}`),
        h('span', { class: 'k' }, 'Width'), h('span', { class: 'mono' }, `${wb ? `${num(wb[0], 2)}–${num(wb[1], 2)}` : '–'} → ${wa ? `${num(wa[0], 2)}–${num(wa[1], 2)}` : '–'} m`),
        h('span', { class: 'k' }, 'Edits'), h('span', { class: 'mono' }, `${counts.applied} applied · ${counts.skipped} skipped · ${counts.failed} failed`)),
      r.error ? h('p', { class: 'st-fail mono' }, r.error) : null,
      (r.edits || []).length ? h('table', { class: 'kv', style: { marginTop: '6px' } }, r.edits.map((e) => h('tr', null,
        h('td', { style: { width: '22%' } }, h('button', { class: 'idlink', onclick: () => app.select(e.id, true) }, e.id), h('span', { class: 'muted' }, ` ${e.kind || ''}`)),
        h('td', null, h('span', { class: `status-${e.status} mono` }, e.status), e.message ? h('span', { class: 'muted' }, ` ${e.message}`) : null)))) : null,
      (r.checks || []).length ? [h('h2', null, 'Checks'), h('div', null, r.checks.map((c) => h('div', null, h('span', { class: `st-${c.status} mono` }, c.status.padEnd(4, ' ')), ' ', c.text)))] : null,
      r.report ? h('details', null, h('summary', { class: 'muted' }, 'Report'), h('pre', { class: 'log' }, r.report)) : null,
    ];
  }

  function draw() {
    if (!app.track) { fill(el); return; }
    const job = app.activeJob;
    const running = job && job.status === 'running';
    const parts = [
      h('div', { class: 'toolrow' },
        h('button', { class: 'primary', disabled: running || !app.buildsAvailable, onclick: () => app.previewBuild() }, 'Preview build'),
        h('button', { disabled: running || !app.geo.preview || !app.lapsAvailable, onclick: () => app.robotLaps(), title: app.geo.preview ? '' : 'Build a preview first' }, 'Robot laps'),
        h('button', { class: 'danger', disabled: running || !app.buildsAvailable, onclick: () => app.apply() }, 'Apply…')),
      h('p', { class: 'muted' }, 'Preview saves the edits, then rebuilds the track from its recipe into out/track-editor/', h('span', { class: 'mono' }, app.track.id), '/preview; data/ is left alone. Apply rebuilds into data/.'),
    ];
    if (!app.buildsAvailable) parts.push(h('p', { class: 'st-warn' }, app.buildsError || 'Builds are not available on this server (no /build endpoint yet).'));
    if (job) {
      const elapsed = ((job.finished ? Date.parse(job.finished) || Date.now() : Date.now()) - (Date.parse(job.started) || job.t0 || Date.now())) / 1000;
      parts.push(h('h2', null, `${job.purpose === 'apply' ? 'Apply' : job.purpose === 'laps' ? 'Robot laps' : 'Preview build'} · `,
        h('span', { class: job.status === 'ok' ? 'st-ok' : job.status === 'failed' ? 'st-fail' : '' }, job.status), h('span', { class: 'muted mono' }, `  ${num(Math.max(0, elapsed), 1)} s · ${job.id}`)));
      logEl = h('pre', { class: 'log' }, (job.log || []).join('\n') || '…');
      parts.push(logEl);
    }
    if (app.lastBuild) parts.push(h('h2', null, `Last build (${app.lastBuild.target || 'preview'})`), buildSummary(app.lastBuild));
    if (app.lastLap) {
      parts.push(h('h2', null, 'Robot laps'));
      const table = lapTimes(app.lastLap);
      const rest = Object.fromEntries(Object.entries(app.lastLap).filter(([k]) => !(table && (k === 'laps' || k === 'times'))));
      if (table) parts.push(table);
      if (Object.keys(rest).length) parts.push(kv(rest));
    }
    fill(el, parts);
    if (logEl) logEl.scrollTop = logEl.scrollHeight;
  }

  return { render };
}
