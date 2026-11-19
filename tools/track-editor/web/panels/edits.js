// Edits tab: every hand edit with its kind, side and s range, enabled and
// note, the selected one's fields; save, undo and redo; what the last
// build did with each edit.

import { h, fill, editColour } from '../dom.js';
import * as E from '../edits.js';
import { sOfGrid } from '../geometry.js';

export function editsPanel(app, el) {
  const render = () => draw();

  function field(label, input, full) {
    return [h('label', null, label), full ? h('div', { class: 'full' }, input) : input];
  }

  /** A select bound to an edit field. */
  function choice(id, key, values, opt = {}) {
    const f = E.find(app.edits, id);
    return h('select', {
      onchange: (ev) => app.change(`${id}: ${key}`, (e) => { E.find(e, id).edit[key] = ev.target.value; }),
      disabled: opt.disabled,
    }, values.map((v) => h('option', { value: v, selected: (f.edit[key] ?? opt.fallback) === v }, v.replace('_', ' '))));
  }

  /** A number bound to an edit field (empty clears it when optional). */
  function number(id, key, attrs, optional) {
    const f = E.find(app.edits, id);
    return h('input', {
      type: 'number', value: f.edit[key] ?? '', ...attrs,
      onchange: (ev) => {
        const v = parseFloat(ev.target.value);
        app.change(`${id}: ${key}`, (e) => {
          const x = E.find(e, id).edit;
          if (Number.isFinite(v)) x[key] = v;
          else if (optional) delete x[key];
        });
      },
    });
  }

  function detail(kind, id) {
    const f = E.find(app.edits, id);
    const e = f.edit;
    const parts = [];
    if (kind === 'edge') parts.push(field('Side', choice(id, 'side', ['left', 'right'])));
    if (kind === 'kerb' || kind === 'runoff') {
      parts.push(field('Action', choice(id, 'action', ['set', 'delete'])));
      parts.push(field('Side', choice(id, 'side', ['left', 'right', 'both'])));
    }
    if (kind === 'kerb' && e.action === 'set') {
      parts.push(field('Kind', choice(id, 'kind', E.KERB_KINDS, { fallback: 'raised' })));
      parts.push(field('Width [m]', number(id, 'width', { min: 0.3, max: 4, step: 0.1, placeholder: 'track' }, true)));
    }
    if (kind === 'runoff' && e.action === 'set') {
      parts.push(field('Surface', choice(id, 'surface', E.RUNOFF_SURFACES)));
      parts.push(field('Depth [m]', number(id, 'depth', { min: 1, max: 200, step: 0.5 }, false)));
    }
    if (kind === 'barrier') {
      parts.push(field('Action', h('span', { class: 'mono' }, e.action)));
      if (e.action === 'add') parts.push(field('Kind', choice(id, 'kind', E.BARRIER_KINDS)));
    }
    if (kind === 'stand') {
      parts.push(field('Name', h('input', { type: 'text', value: e.name || '', onchange: (ev) => app.change(`${id}: name`, (x) => { E.find(x, id).edit.name = ev.target.value; }) })));
      parts.push(field('Kind', choice(id, 'kind', E.STAND_KINDS, { fallback: 'open' })));
      parts.push(field('Height [m]', number(id, 'height', { min: 1, max: 60, step: 0.5 }, true)));
      parts.push(field('Roof', h('input', { type: 'checkbox', checked: !!e.roof, onchange: (ev) => app.change(`${id}: roof`, (x) => { E.find(x, id).edit.roof = ev.target.checked; }) })));
    }
    if (kind === 'pit_lane') {
      parts.push(field('Width [m]', number(id, 'width', { min: 3, max: 30, step: 0.1 }, true)));
    }
    if (kind === 'elevation') parts.push(...elevation(id, e));
    const hd = E.handles(kind, e);
    if (kind !== 'elevation' && hd.length && hd[0].index >= 0) parts.push(field('Points', h('span', { class: 'muted' }, h('span', { class: 'mono' }, `${hd.length}`), ' · Alt+click on the line adds one, right-click on a point removes it')));
    parts.push(h('label', { class: 'full' }, 'Note'));
    parts.push(h('textarea', {
      class: 'full', rows: 2, placeholder: 'Why (shows in reports and notes)',
      onchange: (ev) => app.change(`${id}: note`, (x) => { E.find(x, id).edit.note = ev.target.value || undefined; }),
    }, e.note || ''));
    parts.push(h('div', { class: 'full toolrow' },
      h('button', { class: 'small', onclick: () => app.zoomToEdit(id) }, 'Zoom to'),
      h('span', { class: 'spacer' }),
      h('button', { class: 'small danger', onclick: () => { app.change(`delete ${id}`, (x) => E.remove(x, id)); app.select(null); } }, 'Delete')));
    return h('div', { class: 'edit-detail' }, parts);
  }

  /** An elevation edit's fields and its points (value each, and what was measured there). */
  function elevation(id, e) {
    const kindSelect = (key, values) => h('select', {
      title: key === 'mode' ? 'set: the value there (a height in the terrain\'s datum); shift: added to the measured. Switching converts the values.' : 'Switching starts each point at the profile as it is there',
      onchange: (ev) => app.setElevationKind(id, key, ev.target.value),
    }, values.map((v) => h('option', { value: v, selected: e[key] === v }, v)));
    const unit = e.what === 'bank' ? '°' : 'm';
    const t = app.geo.current || app.primary;
    const live = app.elevation && app.elevation();
    const result = live ? live.results.get(id) : null;
    const rows = e.points.map((p, k) => {
      const s = t ? sOfGrid(t, p) : null;
      const before = result && result.ok ? result.points[k].before : null;
      return h('div', { class: 'elev-point' },
        h('span', { class: 'mono muted' }, s == null ? 's ?' : `s ${s.toFixed(1)}`),
        h('input', {
          type: 'number', step: e.what === 'bank' ? 0.1 : 0.01, value: p[2],
          title: e.mode === 'set' ? (e.what === 'bank' ? 'Bank [deg], left edge up +' : 'Height in the terrain\'s datum [m]') : `Added to the measured [${unit}]`,
          onchange: (ev) => {
            const v = parseFloat(ev.target.value);
            if (Number.isFinite(v)) app.change(`${id}: point ${k + 1}`, (x) => { E.find(x, id).edit.points[k][2] = v; });
          },
        }),
        h('span', { class: 'mono muted', title: 'As measured (and earlier edits) there' }, before == null ? '' : `measured ${before.toFixed(e.what === 'bank' ? 2 : 3)}`),
        h('button', {
          class: 'small', title: 'Remove this point', disabled: e.points.length <= 1,
          onclick: () => app.change(`remove a point of ${id}`, (x) => { E.find(x, id).edit.points.splice(k, 1); }),
        }, '×'));
    });
    return [
      field('What', kindSelect('what', ['height', 'bank'])),
      field('Mode', kindSelect('mode', ['set', 'shift'])),
      field('Blend [m]', number(id, 'blend', { min: 5, max: 1000, step: 5, title: 'The fade into the measured profile beyond the first and last point' }, false)),
      field('Verge [m]', number(id, 'verge', { min: 0, max: 200, step: 1, placeholder: '25', title: 'How far beyond the banked verge the ground beside follows' }, true)),
      field('Source', h('input', {
        type: 'text', value: e.source || '', placeholder: 'where the numbers came from',
        onchange: (ev) => app.change(`${id}: source`, (x) => { E.find(x, id).edit.source = ev.target.value || undefined; }),
      })),
      h('label', { class: 'full' }, `Points [${e.mode === 'set' ? unit : `+${unit}`}] · drag them on the Elevation or Bank row · Z adds more`),
      h('div', { class: 'full elev-points' }, rows),
      result && !result.ok ? h('div', { class: 'full problems mono' }, `not as placed: ${result.error}`) : null,
    ];
  }

  function draw() {
    if (!app.track) { fill(el); return; }
    if (!app.editsAvailable) {
      fill(el, h('p', { class: 'muted' }, app.editsError || 'Edits are not available on this server (no /edits endpoint yet). The map, profiles and notes still work.'));
      return;
    }
    const sOf = (p) => app.sOfGrid(p);
    const statuses = new Map(((app.lastBuild && app.lastBuild.edits) || []).map((x) => [x.id, x]));
    const rows = [];
    const all = E.list(app.edits);
    if (app.edits.start) all.unshift({ kind: 'start', id: 'start', edit: app.edits.start });
    if (app.edits.pit_lane) all.push({ kind: 'pit_lane', id: 'pit_lane', edit: app.edits.pit_lane });
    for (const x of all) {
      const sel = x.id === app.selected;
      const st = statuses.get(x.id);
      const enabled = x.edit.enabled !== false;
      const hasEnabled = x.kind !== 'start' && x.kind !== 'pit_lane';
      rows.push(h('div', {
        class: `edit-row${sel ? ' selected' : ''}${enabled ? '' : ' disabled'}`,
        title: st && st.message ? `${st.status}: ${st.message}` : '',
        onclick: (ev) => { if (ev.target.tagName !== 'INPUT') app.select(sel ? null : x.id); },
        ondblclick: () => app.zoomToEdit(x.id),
      },
      hasEnabled ? h('input', { type: 'checkbox', checked: enabled, title: 'Enabled (off keeps it in the file but out of the build)', onchange: (ev) => app.change(`${x.id}: enabled`, (e) => { E.find(e, x.id).edit.enabled = ev.target.checked; }) }) : h('span'),
      h('span', { class: 'swatch box', style: { background: editColour(x.kind, x.edit) } }),
      h('span', { class: 'id' }, x.id),
      h('span', { class: 'desc' }, `${(E.KIND[x.kind] || { label: x.kind === 'start' ? 'Start' : 'Pit lane' }).label}: ${E.describe(x.kind, x.edit, sOf)}`),
      h('span', { class: `status status-${st ? st.status : ''}` }, st ? st.status : '')));
      if (sel) rows.push(detail(x.kind, x.id));
    }
    const probs = E.problems(app.edits);
    const meta = app.editsMeta || {};
    fill(el,
      h('div', { class: 'toolrow' },
        h('button', { onclick: () => app.save(), disabled: !app.dirty, title: 'Ctrl+S' }, 'Save'),
        h('button', { onclick: () => app.undo(), disabled: !app.history.canUndo(), title: 'Ctrl+Z' }, 'Undo'),
        h('button', { onclick: () => app.redo(), disabled: !app.history.canRedo(), title: 'Ctrl+Y' }, 'Redo'),
        h('button', { onclick: () => app.revert(), disabled: !app.dirty, title: 'Back to the file on disk' }, 'Revert'),
        h('span', { class: app.dirty ? 'st-warn' : 'muted' }, app.dirty ? 'unsaved changes' : 'saved')),
      h('p', { class: 'muted mono', style: { fontSize: '11px', wordBreak: 'break-all' } }, meta.path || ''),
      probs.length ? h('div', { class: 'problems' }, h('div', null, 'The server will refuse these edits:'), probs.map((p) => h('div', { class: 'mono' }, p))) : null,
      all.length ? h('div', { class: 'edit-list' }, rows) : h('p', { class: 'muted' }, 'No edits yet. Pick a tool on the map (E edge, K kerb, R run-off, B barrier, S stand, T start line, Z elevation).'),
      pitLane(),
      meta.text ? h('details', { style: { marginTop: '12px' } }, h('summary', { class: 'muted' }, 'The file as saved'), h('pre', { class: 'log' }, meta.text)) : null,
    );
  }

  function pitLane() {
    if (app.edits.pit_lane) return null;
    return h('div', { class: 'toolrow', style: { marginTop: '10px' } },
      h('span', { class: 'muted' }, 'Pit lane width'),
      h('input', { type: 'number', min: 3, max: 30, step: 0.1, placeholder: 'm', id: 'pit-width' }),
      h('button', { class: 'small', onclick: () => {
        const v = parseFloat(document.getElementById('pit-width').value);
        if (!Number.isFinite(v)) return;
        app.change('pit lane width', (e) => { e.pit_lane = { width: v }; });
        app.select('pit_lane');
      } }, 'Set'));
  }

  return { render };
}
