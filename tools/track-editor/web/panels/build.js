// Build tab: preview build (saves first), robot laps on the preview,
// apply behind a confirmation; the running job's live log and the last
// results (edits applied or not, checks, length and width before -> after).

import { h, fill, num } from '../dom.js';

export function buildPanel(app, el) {
  let logEl = null;
  let logOpen = false;
  const render = () => draw();

  /** The lap job's result: `{laps: [{lap, time, seconds}], best, offs: [{lap, s}], valid, marshal_rescues, summary}`. */
  function lapResult(r) {
    const laps = Array.isArray(r.laps) ? r.laps : [];
    const offs = Array.isArray(r.offs) ? r.offs : [];
    const best = laps.reduce((b, l) => (l.seconds != null && (b == null || l.seconds < b) ? l.seconds : b), null);
    const sLink = (s) => h('button', { class: 'idlink mono', title: 'Show on the map', onclick: () => app.centreOnS(s) }, num(s, 0));
    const failed = r.ok === false;
    return [
      h('div', { class: 'summary-grid' },
        h('span', { class: 'k' }, 'Result'), h('span', { class: failed ? 'st-fail' : 'st-ok' }, failed ? 'failed' : 'ok'),
        h('span', { class: 'k' }, 'Valid laps'), h('span', { class: 'mono' }, r.valid || '–'),
        h('span', { class: 'k' }, 'Marshal'), h('span', { class: 'mono' }, `${r.marshal_rescues ?? 0} rescues`),
        r.replay ? [h('span', { class: 'k' }, 'Replay'), h('span', { class: 'mono path', title: `drive replay ${r.replay}` }, String(r.replay).split(/[\\/]/).pop())] : null),
      r.error ? h('p', { class: 'st-fail mono' }, r.error) : null,
      laps.length ? h('table', { class: 'kv', style: { marginTop: '6px' } },
        h('tr', null, h('th', null, 'Lap'), h('th', { class: 'num' }, 'Time'), h('th', null, 'Track limits at s [m]')),
        laps.map((l) => {
          const off = offs.filter((o) => o.lap === l.lap && o.s != null);
          return h('tr', null,
            h('td', { class: 'mono' }, `${l.lap}`),
            h('td', { class: `num mono${l.seconds === best ? ' best' : ''}` }, l.time || num(l.seconds, 3)),
            h('td', null, off.length ? off.map((o, k) => [k ? ', ' : '', sLink(o.s)]) : h('span', { class: 'muted' }, 'valid')));
        })) : h('p', { class: 'muted' }, 'No lap finished.'),
      r.summary ? h('details', null, h('summary', { class: 'muted' }, "drive's summary"), h('pre', { class: 'log' }, JSON.stringify(r.summary, null, 1))) : null,
    ];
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
    if (r.length == null && (r.ok === false || r.jobError)) {
      // Failed before a lap was built: only why.
      return [h('div', { class: 'summary-grid' }, h('span', { class: 'k' }, 'Result'), h('span', { class: 'st-fail' }, 'failed')),
        h('p', { class: 'st-fail mono error-box' }, r.error || r.jobError || 'no summary; see the log')];
    }
    return [
      h('div', { class: 'summary-grid' },
        h('span', { class: 'k' }, 'Result'), h('span', { class: r.ok === false || r.jobError ? 'st-fail' : 'st-ok' }, r.ok === false || r.jobError ? 'failed' : 'ok'),
        h('span', { class: 'k' }, 'Length'), h('span', { class: 'mono' }, `${before ? num(before.length, 2) : '–'} → ${num(r.length ?? (after && after.length), 2)} m`),
        h('span', { class: 'k' }, 'Stations'), h('span', { class: 'mono' }, `${before ? before.n : '–'} → ${r.stations ?? (after ? after.n : '–')}`),
        h('span', { class: 'k' }, 'Width'), h('span', { class: 'mono' }, `${wb ? `${num(wb[0], 2)}–${num(wb[1], 2)}` : '–'} → ${wa ? `${num(wa[0], 2)}–${num(wa[1], 2)}` : '–'} m`),
        h('span', { class: 'k' }, 'Edits'), h('span', { class: 'mono' }, `${counts.applied} applied · ${counts.skipped} skipped · ${counts.failed} failed`)),
      r.error || r.jobError ? h('p', { class: 'st-fail mono error-box' }, r.error || r.jobError) : null,
      (r.edits || []).length ? h('table', { class: 'kv', style: { marginTop: '6px' } }, r.edits.map((e) => h('tr', null,
        h('td', { style: { width: '22%' } }, h('button', { class: 'idlink', onclick: () => app.select(e.id, true) }, e.id), h('span', { class: 'muted' }, ` ${e.kind || ''}`)),
        h('td', null, h('span', { class: `status-${e.status} mono` }, e.status), e.message ? h('span', { class: 'muted' }, ` ${e.message}`) : null)))) : null,
      (r.checks || []).length ? checks(r.checks) : null,
      r.report ? h('details', null, h('summary', { class: 'muted' }, 'Report'), h('pre', { class: 'log' }, Array.isArray(r.report) ? r.report.join('\n') : String(r.report))) : null,
    ];
  }

  /** The build's checks: warnings and failures listed, the passes folded. */
  function checks(list) {
    const row = (c) => h('div', { class: 'check' }, h('span', { class: `st-${c.status} mono` }, c.status.padEnd(4, ' ')), ' ', c.text);
    const bad = list.filter((c) => c.status !== 'ok'), ok = list.filter((c) => c.status === 'ok');
    return [
      h('h2', null, 'Checks ', h('span', { class: 'muted mono' }, `${ok.length} ok · ${bad.filter((c) => c.status === 'warn').length} warn · ${bad.filter((c) => c.status === 'fail').length} fail`)),
      bad.map(row),
      ok.length ? h('details', null, h('summary', { class: 'muted' }, `${ok.length} passed`), ok.map(row)) : null,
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
      if (job.status === 'failed' && job.error) parts.push(h('p', { class: 'st-fail mono error-box' }, job.error));
      logEl = h('pre', { class: 'log' }, (job.log || []).join('\n') || '…');
      const cmd = job.command ? h('p', { class: 'mono muted cmd', title: 'The command line, to run it by hand' }, job.command) : null;
      // Open while it runs or after it failed; a finished job's results
      // are below, its output folded (open stays open across updates).
      const open = job.status !== 'ok' || logOpen;
      parts.push(h('details', { open, ontoggle: (ev) => { if (job.status === 'ok') logOpen = ev.target.open; } },
        h('summary', { class: 'muted' }, `Output, ${(job.log || []).length} lines, and the command`), cmd, logEl));
    }
    if (app.lastLap) parts.push(h('h2', null, `Robot laps (${app.lastLap.build || 'preview'} build)`), lapResult(app.lastLap));
    if (app.lastBuild) parts.push(h('h2', null, `Last build (${app.lastBuild.target || 'preview'})`), buildSummary(app.lastBuild));
    fill(el, parts);
    if (logEl) logEl.scrollTop = logEl.scrollHeight;
  }

  return { render };
}
