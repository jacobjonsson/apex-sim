// Findings tab (APE-412): the server's suspicious places on the shown
// build (`/api/track/{id}/findings`), sorted by s and coloured by
// severity, filtered by kind and severity; a click zooms the map to the
// stretch and pins its middle station (the cross-section follows), "Make
// a note" pins a note with the finding's text. Also the map's markers and
// the profiles' band.

import { h, fill, num } from '../dom.js';
import { stationAtS, gridToFrame } from '../geometry.js';
import { filterFindings, countFindings, severityBand, findingNote, stretchMiddle, SEVERITIES, inStretch } from '../inspect-logic.js';

export const SEVERITY_COLOURS = { info: '#7f9fc4', warn: '#d9aa3c', fail: '#e06a5f' };

export function findingsPanel(app, el) {
  let data = null, error = null, loadedFor = null, loading = null;
  let minSeverity = app.store.get('findingsSeverity', 'info');
  let hidden = new Set(app.store.get('findingsHidden', []));

  async function load(force) {
    if (!app.track) return;
    const key = `${app.track.id}:${app.build}:${app.stamp[app.build]}`;
    if (!force && (loadedFor === key || loading === key)) return;
    loading = key;
    try {
      const r = await app.api.findings(app.track.id, app.build);
      if (loading !== key) return;
      data = r; error = null;
    } catch (e) {
      if (loading !== key) return;
      data = null;
      error = e.missing ? 'Findings are not available on this server.' : e.message;
    }
    loadedFor = key; loading = null;
    publish();
    draw();
  }

  /** The list the map, the profiles and the band show (the filters applied). */
  function shown() {
    return data ? filterFindings(data.findings, { kinds: new Set((data.kinds || []).map((k) => k.kind).filter((k) => !hidden.has(k))), minSeverity }) : [];
  }

  function publish() {
    const list = shown();
    app.findings = list;
    const t = app.primary;
    app.findingsBand = t ? severityBand(t.s, t.length, list) : null;
    if (app.selectedFinding && !list.some((f) => f.id === app.selectedFinding)) app.selectedFinding = null;
    const badge = document.getElementById('findings-count');
    if (badge) badge.textContent = data ? `${list.length}` : '';
    app.profiles.invalidate();
    app.requestRender();
  }

  function go(f) {
    const t = app.primary;
    if (!t) return;
    app.selectedFinding = f.id;
    // Zoom to the stretch's stations (and the marker), pin its middle.
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    const grow = (x, y) => { x0 = Math.min(x0, x); y0 = Math.min(y0, y); x1 = Math.max(x1, x); y1 = Math.max(y1, y); };
    for (let i = 0; i < t.n; i++) if (inStretch(t.s[i], f.s_from, f.s_to)) { grow(t.lex[i], t.ley[i]); grow(t.rex[i], t.rey[i]); }
    if (f.at) { const [x, y] = gridToFrame(t.origin, f.at); grow(x, y); }
    if (Number.isFinite(x0)) {
      const pad = Math.max(25, 0.25 * Math.max(x1 - x0, y1 - y0));
      app.map.fit([x0 - pad, y0 - pad, x1 + pad, y1 + pad]);
    }
    const mid = stretchMiddle(f.s_from, f.s_to, t.length);
    app.pinned = stationAtS(t, mid);
    app.setCursorS(mid, 'finding');
    app.profiles.reveal(mid);
    app.emit('cursor');
    app.requestRender();
    draw();
  }

  async function makeNote(f) {
    const t = app.primary;
    const { title, text } = findingNote(f);
    try {
      await app.api.addNote(app.track.id, { at: f.at, s: t ? Math.round(stretchMiddle(f.s_from, f.s_to, t.length) * 10) / 10 : undefined, text, title, author: app.author });
      await app.loadNotes();
      app.banner(`Note pinned for ${f.id}: ${title}`, [], 4000);
    } catch (e) { app.error('Cannot pin the note', e); }
  }

  function draw() {
    if (!app.track) { fill(el); return; }
    const head = h('div', { class: 'toolrow' },
      h('span', { class: 'muted' }, `${app.build} build`),
      h('span', { class: 'spacer' }),
      h('label', { class: 'muted' }, 'At least ',
        h('select', { onchange: (ev) => { minSeverity = ev.target.value; app.store.set('findingsSeverity', minSeverity); publish(); draw(); } },
          SEVERITIES.map((s) => h('option', { value: s, selected: s === minSeverity }, s)))),
      h('button', { class: 'small', onclick: () => load(true), title: 'Ask the server again' }, 'Refresh'));
    if (error) { fill(el, head, h('p', { class: 'muted' }, error)); return; }
    if (!data) { fill(el, head, h('p', { class: 'muted' }, 'Loading…')); return; }
    const all = countFindings(data.findings);
    const chips = h('div', { class: 'finding-kinds' }, (data.kinds || []).filter((k) => all.kinds[k.kind]).map((k) => h('button', {
      class: `chip${hidden.has(k.kind) ? '' : ' on'}`,
      title: k.what,
      onclick: () => { if (hidden.has(k.kind)) hidden.delete(k.kind); else hidden.add(k.kind); app.store.set('findingsHidden', [...hidden]); publish(); draw(); },
    }, k.kind.replace(/_/g, ' '), h('span', { class: 'mono muted' }, ` ${all.kinds[k.kind]}`))));
    const list = shown();
    const sel = list.find((f) => f.id === app.selectedFinding);
    const detail = sel ? h('div', { class: 'finding-detail' },
      h('div', { class: 'toolrow' },
        h('span', { class: 'sev', style: { background: SEVERITY_COLOURS[sel.severity] } }),
        h('b', { style: { flex: '1' } }, `${sel.id} · ${sel.kind.replace(/_/g, ' ')}`),
        h('button', { class: 'small', onclick: () => go(sel) }, 'Go to'),
        h('button', { class: 'small primary', onclick: () => makeNote(sel), disabled: !app.notesAvailable, title: 'Pin a note with this text at the finding' }, 'Make a note'),
        h('button', { class: 'small', onclick: () => { app.selectedFinding = null; app.requestRender(); app.profiles.requestRender(); draw(); }, title: 'Close' }, '×')),
      h('p', null, sel.message),
      h('p', { class: 'mono muted', style: { fontSize: '11px' } },
        `${sel.severity} · s ${num(sel.s_from, 1)}–${num(sel.s_to, 1)}${sel.side ? ` · ${sel.side}` : ''} · value ${sel.value} · E ${num(sel.at[0], 2)} N ${num(sel.at[1], 2)}`)) : null;
    fill(el, head,
      h('p', { class: 'muted mono', style: { fontSize: '11px' } },
        `${data.findings.length} findings · ${all.severity.fail} fail · ${all.severity.warn} warn · ${all.severity.info} info${data.csv ? '' : ' · no measurement file'}`),
      (data.notes || []).map((n) => h('p', { class: 'muted', style: { fontSize: '11px' } }, n)),
      chips,
      detail,
      list.length ? h('div', { class: 'finding-list' }, list.map((f) => h('div', {
        class: `finding-row${f.id === app.selectedFinding ? ' selected' : ''}`,
        onclick: () => go(f),
        title: f.message,
      },
      h('span', { class: 'sev', style: { background: SEVERITY_COLOURS[f.severity] } }),
      h('span', { class: 'mono' }, `${num(f.s_from, 0)}–${num(f.s_to, 0)}`),
      h('span', { class: 'what' }, f.kind.replace(/_/g, ' '), f.side ? h('span', { class: 'muted' }, ` · ${f.side}`) : null),
      h('span', { class: 'mono muted' }, f.id)))) : h('p', { class: 'muted' }, 'Nothing with these filters.'));
  }

  app.on('geometry', () => load());
  return {
    load,
    render() {
      if (app.track && loadedFor !== `${app.track.id}:${app.build}:${app.stamp[app.build]}`) load();
      draw();
    },
  };
}

/** Finding markers on the map (screen space): a diamond each, by severity. */
export function drawFindings(ctx, map, list, origin, selected) {
  for (const f of list || []) {
    if (!f.at) continue;
    const [x, y] = map.toScreen(f.at[0] - origin[0], f.at[1] - origin[1]);
    if (x < -20 || y < -20 || x > map.w + 20 || y > map.h + 20) continue;
    const r = f.id === selected ? 8 : 5.5;
    ctx.beginPath();
    ctx.moveTo(x, y - r); ctx.lineTo(x + r, y); ctx.lineTo(x, y + r); ctx.lineTo(x - r, y); ctx.closePath();
    ctx.fillStyle = SEVERITY_COLOURS[f.severity] || '#ccc';
    ctx.fill();
    ctx.lineWidth = f.id === selected ? 2.5 : 1;
    ctx.strokeStyle = f.id === selected ? '#ffffff' : 'rgba(10,12,14,0.9)';
    ctx.stroke();
  }
}

/** The finding marker under a CSS px point, or null. */
export function findingAt(map, list, origin, sx, sy) {
  let best = null, bd = 9;
  for (const f of list || []) {
    if (!f.at) continue;
    const [x, y] = map.toScreen(f.at[0] - origin[0], f.at[1] - origin[1]);
    const d = Math.hypot(sx - x, sy - y);
    if (d < bd) { bd = d; best = f; }
  }
  return best;
}
