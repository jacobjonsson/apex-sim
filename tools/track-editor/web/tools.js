// The map's edit tools (APE-414) and how edits are drawn: select and drag
// handles, draw an edge or a centreline stretch, set or delete kerbs and
// run-off over a stretch, add or delete barriers, trace a stand, move the
// start line, set the road's height or bank (APE-424: points on the lap,
// their values set in the profiles), pin a note. Points are clicked in the
// shown build's frame and stored on the source grid (grid = origin + frame
// point, to the cm).

import { h, fill, C, editColour, signed } from './dom.js';
import { cm, locate, sOfGrid, stationAtS, stretch, polylineDistance, pointInPolygon, frameToGrid } from './geometry.js';
import * as E from './edits.js';

export const TOOLS = [
  { key: 'select', label: 'Select', kb: 'V' },
  null,
  { key: 'edge', label: 'Edge', kb: 'E' },
  { key: 'centreline', label: 'Centreline', kb: 'C' },
  { key: 'kerb', label: 'Kerb', kb: 'K' },
  { key: 'runoff', label: 'Run-off', kb: 'R' },
  { key: 'barrier', label: 'Barrier', kb: 'B' },
  { key: 'barrier-delete', label: 'Delete barrier', kb: 'D' },
  { key: 'stand', label: 'Stand', kb: 'S' },
  { key: 'start', label: 'Start line', kb: 'T' },
  { key: 'elevation', label: 'Elevation', kb: 'Z' },
  null,
  { key: 'note', label: 'Note', kb: 'N' },
];

const HELP = {
  select: 'Click an edit to select it · drag its handles · Alt+click adds a point · right-click removes one · Delete removes the edit · drag the map to pan',
  edge: 'Click points along the asphalt edge · double-click or Enter finishes · Backspace drops the last · Tab swaps side · Esc cancels',
  centreline: 'Click points along the new centreline, in driving order · double-click or Enter finishes · Esc cancels',
  kerb: 'Click where the stretch starts, then where it ends (driving order)',
  runoff: 'Click where the stretch starts, then where it ends (driving order)',
  barrier: 'Click points along the barrier · double-click or Enter finishes · Esc cancels',
  'barrier-delete': 'Click on a barrier to delete it (every barrier within 2 m of the point goes)',
  stand: 'Click the corners · double-click or Enter closes it · Esc cancels',
  start: 'Click on the lap where the start line goes',
  elevation: 'Click on the Elevation or Bank row under the map (or on the lap) to add a point · in the profile drag a point up or down for its value, sideways along the lap · right-click removes it',
  note: 'Click on the map to pin a note',
};

let font = null;
function labelFont() {
  if (!font) font = `11px ${getComputedStyle(document.documentElement).getPropertyValue('--mono').trim() || 'monospace'}`;
  return font;
}

const DEFAULT_OPTS = {
  side: 'left',
  kerbAction: 'set', kerbSide: 'auto', kerbKind: 'raised', kerbWidth: '',
  runoffAction: 'set', runoffSide: 'auto', runoffSurface: 'gravel', runoffDepth: 20,
  barrierKind: 'tyre_wall',
  standName: '', standKind: 'open', standHeight: 8, standRoof: false,
  elevWhat: 'height', elevMode: 'set', elevBlend: 30,
};

export class Tools {
  constructor(app) {
    this.app = app;
    this.tool = 'select';
    this.opts = { ...DEFAULT_OPTS, ...(app.store.get('toolOpts', {}) || {}) };
    this.draft = null; // {points: [[x, y] frame], first: {s, side}}
    this.cursor = null; // frame point under the mouse
    this.dragging = null; // {id, handle}
    this.toolbar = document.getElementById('toolbar');
    this.optionsEl = document.getElementById('tool-options');
    this.hintEl = document.getElementById('tool-hint');
    this.renderToolbar();
  }

  get t() { return this.app.primary; }
  get origin() { return this.t ? this.t.origin : [0, 0, 0]; }
  toGrid(p) { const g = frameToGrid(this.origin, p[0], p[1]); return [cm(g[0]), cm(g[1])]; }
  toFrame(g) { return [g[0] - this.origin[0], g[1] - this.origin[1]]; }

  renderToolbar() {
    const editsOk = this.app.editsAvailable;
    fill(this.toolbar, TOOLS.map((tl) => {
      if (!tl) return h('div', { class: 'group-sep' });
      const needsEdits = tl.key !== 'select' && tl.key !== 'note';
      const disabled = (needsEdits && !editsOk) || (tl.key === 'note' && !this.app.notesAvailable);
      return h('button', {
        class: this.tool === tl.key ? 'on' : '',
        disabled,
        title: disabled ? 'not available on this server' : `${tl.label} (${tl.kb})`,
        onclick: () => this.setTool(tl.key),
      }, tl.label, h('kbd', null, tl.kb));
    }));
    this.renderOptions();
  }

  setTool(key) {
    const tl = TOOLS.find((x) => x && x.key === key);
    if (!tl) return;
    if (key !== 'select' && key !== 'note' && !this.app.editsAvailable) return;
    if (key === 'note' && !this.app.notesAvailable) return;
    this.tool = key;
    this.draft = null;
    this.app.map.canvas.style.cursor = key === 'select' ? '' : 'crosshair';
    this.renderToolbar();
    this.updateHint();
    this.app.requestRender();
  }

  saveOpts() { this.app.store.set('toolOpts', this.opts); }

  renderOptions() {
    const o = this.opts;
    const el = this.optionsEl;
    const seg = (key, values, labels) => h('span', { class: 'seg' }, values.map((v, k) => h('button', {
      class: `small ${o[key] === v ? 'on' : ''}`,
      onclick: () => { o[key] = v; this.saveOpts(); this.renderOptions(); this.updateHint(); this.app.requestRender(); },
    }, labels ? labels[k] : v)));
    const select = (key, values) => h('select', { onchange: (e) => { o[key] = e.target.value; this.saveOpts(); } }, values.map((v) => h('option', { value: v, selected: o[key] === v }, v.replace('_', ' '))));
    const number = (key, attrs) => h('input', { type: 'number', value: o[key], ...attrs, onchange: (e) => { o[key] = e.target.value; this.saveOpts(); } });
    const label = (text, ...c) => h('label', null, text, ...c);
    let parts = [];
    switch (this.tool) {
      case 'edge': parts = [label('Side', seg('side', ['left', 'right']))]; break;
      case 'kerb':
        parts = [label('Action', seg('kerbAction', ['set', 'delete'])), label('Side', seg('kerbSide', ['auto', 'left', 'right', 'both']))];
        if (o.kerbAction === 'set') parts.push(label('Kind', seg('kerbKind', E.KERB_KINDS)), label('Width', number('kerbWidth', { min: 0.3, max: 4, step: 0.1, placeholder: 'track', title: 'Beyond the asphalt edge [m]; empty: the track\'s kerb width' }), 'm'));
        break;
      case 'runoff':
        parts = [label('Action', seg('runoffAction', ['set', 'delete'])), label('Side', seg('runoffSide', ['auto', 'left', 'right', 'both']))];
        if (o.runoffAction === 'set') parts.push(label('Surface', seg('runoffSurface', E.RUNOFF_SURFACES)), label('Depth', number('runoffDepth', { min: 1, max: 200, step: 0.5, title: 'Beyond the kerb\'s outer edge [m]' }), 'm'));
        break;
      case 'barrier': parts = [label('Kind', select('barrierKind', E.BARRIER_KINDS))]; break;
      case 'elevation':
        parts = [
          label('What', seg('elevWhat', ['height', 'bank'])),
          label('Mode', seg('elevMode', ['set', 'shift'])),
          label('Blend', number('elevBlend', { min: 5, max: 1000, step: 5, title: 'How far beyond the first and last point the edit fades into the measured profile [m]' }), 'm'),
        ];
        break;
      case 'stand':
        parts = [
          label('Name', h('input', { type: 'text', value: o.standName, placeholder: 'e.g. Tarzan, outside', onchange: (e) => { o.standName = e.target.value; this.saveOpts(); } })),
          label('Kind', seg('standKind', E.STAND_KINDS)),
          label('Height', number('standHeight', { min: 1, max: 60, step: 0.5 }), 'm'),
          label(h('input', { type: 'checkbox', checked: o.standRoof, onchange: (e) => { o.standRoof = e.target.checked; this.saveOpts(); } }), 'Roof'),
        ];
        break;
      default: break;
    }
    fill(el, parts, h('span', { class: 'help' }, HELP[this.tool] || ''));
    el.hidden = false;
  }

  /** The kerb or run-off side for a stretch: the option, or the side of the first click. */
  stretchSide(kind, offset) {
    const opt = kind === 'kerb' ? this.opts.kerbSide : this.opts.runoffSide;
    if (opt !== 'auto') return opt;
    return offset >= 0 ? 'left' : 'right';
  }

  // ----- pointer -----

  pointer(kind, ev, world, screen) {
    const app = this.app;
    if (!this.t) return false;
    if (kind === 'down') return this.down(ev, world, screen);
    if (kind === 'drag') { this.dragTo(world, ev); return true; }
    if (kind === 'up') { this.dragEnd(); return true; }
    if (kind === 'context') { this.context(world, screen); return true; }
    if (kind === 'dblclick') { this.dblclick(screen); return true; }
    if (kind !== 'click') return false;
    switch (this.tool) {
      case 'select': this.selectAt(world, screen, ev); break;
      case 'edge': case 'centreline': case 'barrier': case 'stand':
        if (!this.draft) this.draft = { points: [] };
        this.draft.points.push(world);
        break;
      case 'kerb': case 'runoff': this.stretchClick(world); break;
      case 'elevation': {
        // A point at the lap's centre there, its value the profile's as
        // it is (drag it in the profiles).
        const l = locate(this.t, world[0], world[1]);
        if (!l) break;
        app.addElevationPoint(this.opts.elevWhat, l.s, null);
        break;
      }
      case 'barrier-delete': this.barrierDelete(world, screen); break;
      case 'start': {
        const l = locate(this.t, world[0], world[1]);
        if (!l) break;
        app.change('move the start line', (e) => { e.start = { ...(e.start || {}), at: this.toGrid([this.t.x[l.i], this.t.y[l.i]]) }; });
        app.select('start');
        this.setTool('select');
        break;
      }
      case 'note': {
        const l = locate(this.t, world[0], world[1]);
        app.newNote(this.toGrid(world), l ? l.s : null);
        this.setTool('select');
        break;
      }
      default: break;
    }
    this.updateHint();
    app.requestRender();
    return true;
  }

  /** Press: a handle of the selected edit (or any edit's handle) starts a drag. */
  down(ev, world, screen) {
    if (this.tool !== 'select' || ev.altKey || !this.app.show.edits) return false;
    const hit = this.handleAt(screen);
    if (!hit) return false;
    this.app.select(hit.id);
    this.dragging = { id: hit.id, handle: hit.handle, recorded: false };
    return true;
  }

  dragTo(world) {
    const d = this.dragging;
    if (!d) return;
    const f = E.find(this.app.edits, d.id);
    if (!f) return;
    let p = world;
    // Stretch ends, the start and elevation points snap to the lap's centreline.
    if (f.kind === 'kerb' || f.kind === 'runoff' || f.kind === 'start' || f.kind === 'elevation') {
      const l = locate(this.t, world[0], world[1]);
      if (l) p = [this.t.x[l.i], this.t.y[l.i]];
      this.app.setCursorStation(l ? l.i : null, 'map');
    }
    if (!d.recorded) { this.app.beginChange(); d.recorded = true; }
    E.setHandlePoint(f.edit, d.handle, this.toGrid(p));
    this.app.changed(false);
  }

  dragEnd() {
    if (this.dragging && this.dragging.recorded) this.app.changed(true);
    this.dragging = null;
  }

  /** Right-click: remove the handle's point (polylines above their minimum). */
  context(world, screen) {
    if (this.draft) { this.draft.points.pop(); if (!this.draft.points.length) this.draft = null; this.app.requestRender(); return; }
    const hit = this.handleAt(screen);
    if (!hit || hit.handle.index < 0) return;
    const f = E.find(this.app.edits, hit.id);
    const arr = f.edit[hit.handle.key];
    if (arr.length <= E.minPoints(f.kind, f.edit)) { this.flash(`${hit.id} needs ${E.minPoints(f.kind, f.edit)} points`); return; }
    this.app.change(`remove a point of ${hit.id}`, (e) => { E.find(e, hit.id).edit[hit.handle.key].splice(hit.handle.index, 1); });
    this.app.select(hit.id);
  }

  dblclick(screen) {
    if (!this.draft) return;
    const pts = this.draft.points;
    // The double-click's two clicks added the same point twice.
    if (pts.length >= 2) {
      const a = this.app.map.toScreen(...pts[pts.length - 1]), b = this.app.map.toScreen(...pts[pts.length - 2]);
      if (Math.hypot(a[0] - b[0], a[1] - b[1]) < 5) pts.pop();
    }
    this.finish();
  }

  selectAt(world, screen, ev) {
    const app = this.app;
    if (app.show.notes) {
      const n = app.noteAt(screen);
      if (n) { app.selectNote(n.id); return; }
    }
    const finding = app.findingAt && app.findingAt(screen);
    if (finding) { app.selectFinding(finding.id); return; }
    if (app.show.edits) {
      const id = this.editAt(screen);
      if (id) {
        const f = E.find(app.edits, id);
        // Alt+click on the selected polyline adds a point there.
        if (ev.altKey && id === app.selected && f && E.handles(f.kind, f.edit).some((hh) => hh.index >= 0)) {
          if (f.kind === 'elevation') {
            const l = locate(this.t, world[0], world[1]);
            if (l) app.addElevationPoint(f.edit.what, l.s, null);
            return;
          }
          this.insertPoint(f, world);
          return;
        }
        app.select(id);
        return;
      }
    }
    app.select(null);
    const l = locate(this.t, world[0], world[1]);
    if (l) app.pinStation(l.i);
  }

  insertPoint(f, world) {
    const key = E.handles(f.kind, f.edit)[0].key;
    const pts = f.edit[key].map((g) => this.toFrame(g));
    const r = polylineDistance(pts, world[0], world[1], f.kind === 'stand');
    if (r.seg < 0) return;
    const id = f.edit.id;
    this.app.change(`add a point to ${id}`, (e) => { E.find(e, id).edit[key].splice(r.seg + 1, 0, this.toGrid([r.x, r.y])); });
  }

  stretchClick(world) {
    const l = locate(this.t, world[0], world[1]);
    if (!l) return;
    const kind = this.tool;
    if (!this.draft) {
      this.draft = { first: { i: l.i, s: l.s, side: this.stretchSide(kind, l.offset) } };
      return;
    }
    const a = this.draft.first;
    const from = this.toGrid([this.t.x[a.i], this.t.y[a.i]]);
    const to = this.toGrid([this.t.x[l.i], this.t.y[l.i]]);
    const o = this.opts;
    let fields;
    if (kind === 'kerb') {
      fields = { action: o.kerbAction, side: a.side, from, to };
      if (o.kerbAction === 'set') {
        fields.kind = o.kerbKind;
        const w = parseFloat(o.kerbWidth);
        if (Number.isFinite(w)) fields.width = Math.min(E.KERB_WIDTH[1], Math.max(E.KERB_WIDTH[0], w));
      }
    } else {
      fields = { action: o.runoffAction, side: a.side, from, to };
      if (o.runoffAction === 'set') {
        fields.surface = o.runoffSurface;
        const d = parseFloat(o.runoffDepth);
        fields.depth = Number.isFinite(d) ? Math.min(E.RUNOFF_DEPTH[1], Math.max(E.RUNOFF_DEPTH[0], d)) : 20;
      }
    }
    this.draft = null;
    let id;
    this.app.change(`${fields.action} ${kind}`, (e) => { id = E.add(e, kind, fields).id; });
    this.app.select(id);
  }

  barrierDelete(world, screen) {
    const g = this.t.raw.barriers || [];
    let best = null;
    for (const b of g) {
      const r = polylineDistance(b.points, world[0], world[1]);
      if (!best || r.d < best.r.d) best = { b, r };
    }
    if (!best || best.r.d * this.app.map.scale > 12) { this.flash('no barrier here'); return; }
    const at = this.toGrid([best.r.x, best.r.y]);
    let id;
    this.app.change('delete a barrier', (e) => { id = E.add(e, 'barrier', { action: 'delete', points: [at] }).id; });
    this.app.select(id);
    this.setTool('select');
  }

  /** Ends a polyline draft into an edit. */
  finish() {
    const d = this.draft;
    if (!d || !d.points) return;
    const kind = this.tool;
    const need = kind === 'stand' ? 3 : 2;
    if (d.points.length < need) { this.flash(`needs ${need} or more points`); return; }
    const pts = d.points.map((p) => this.toGrid(p));
    const o = this.opts;
    let fields;
    if (kind === 'edge') fields = { side: o.side, points: pts };
    else if (kind === 'centreline') fields = { points: pts };
    else if (kind === 'barrier') fields = { action: 'add', kind: o.barrierKind, points: pts };
    else if (kind === 'stand') {
      fields = { name: o.standName || 'Stand', kind: o.standKind, corners: pts };
      const ht = parseFloat(o.standHeight);
      if (Number.isFinite(ht)) fields.height = ht;
      if (o.standRoof) fields.roof = true;
    } else return;
    this.draft = null;
    let id;
    this.app.change(`draw ${kind}`, (e) => { id = E.add(e, kind, fields).id; });
    this.app.select(id);
    this.setTool('select');
  }

  /** Keys while the map has focus: returns true when handled. */
  key(ev) {
    if (ev.key === 'Escape') {
      if (this.draft) { this.draft = null; this.app.requestRender(); this.updateHint(); return true; }
      if (this.tool !== 'select') { this.setTool('select'); return true; }
      return false;
    }
    if (ev.key === 'Enter' && this.draft && this.draft.points) { this.finish(); return true; }
    if (ev.key === 'Backspace' && this.draft && this.draft.points) {
      this.draft.points.pop();
      if (!this.draft.points.length) this.draft = null;
      this.app.requestRender();
      return true;
    }
    if (ev.key === 'Tab' && this.tool === 'edge') {
      this.opts.side = this.opts.side === 'left' ? 'right' : 'left';
      this.saveOpts(); this.renderOptions(); this.updateHint(); this.app.requestRender();
      return true;
    }
    return false;
  }

  // ----- hit tests -----

  /** The handle under a CSS px point: {id, handle}, the selected edit first. */
  handleAt(screen) {
    const app = this.app;
    const cands = [];
    if (app.selected) { const f = E.find(app.edits, app.selected); if (f) cands.push({ ...f, id: app.selected }); }
    for (const x of E.list(app.edits)) if (x.id !== app.selected) cands.push(x);
    if (app.edits.start && app.selected !== 'start') cands.push({ kind: 'start', edit: app.edits.start, id: 'start' });
    for (const c of cands) {
      for (const hd of E.handles(c.kind, c.edit)) {
        const g = E.handlePoint(c.edit, hd);
        if (!g) continue;
        const [x, y] = app.map.toScreen(...this.toFrame(g));
        if (Math.hypot(x - screen[0], y - screen[1]) <= 7) return { id: c.id || c.edit.id, handle: hd };
      }
    }
    return null;
  }

  /** The edit under a CSS px point (within 6 px of its line or inside a stand). */
  editAt(screen) {
    const app = this.app, map = app.map;
    const S = (g) => map.toScreen(...this.toFrame(g));
    let best = null, bd = 7;
    const consider = (id, d) => { if (d < bd) { bd = d; best = id; } };
    for (const x of E.list(app.edits)) {
      const e = x.edit;
      if (x.kind === 'kerb' || x.kind === 'runoff') {
        const pts = this.stretchLine(x.kind, e).flat();
        if (pts.length) consider(e.id, polylineDistance(pts.map((p) => map.toScreen(...p)), ...screen).d);
      } else if (x.kind === 'elevation') {
        const pts = this.elevationLine(e, false).map((p) => map.toScreen(...p));
        if (pts.length) consider(e.id, polylineDistance(pts, ...screen).d);
      } else if (x.kind === 'stand') {
        const pts = e.corners.map(S);
        if (pointInPolygon(pts, ...screen)) consider(e.id, 3);
        else consider(e.id, polylineDistance(pts, ...screen, true).d);
      } else {
        const pts = e.points.map(S);
        consider(e.id, polylineDistance(pts, ...screen).d);
      }
    }
    if (app.edits.start) {
      const [x, y] = S(app.edits.start.at);
      consider('start', Math.hypot(x - screen[0], y - screen[1]) - 3);
    }
    return best;
  }

  /**
   * A kerb or run-off edit's stretch as frame polylines, one per side, just
   * outside the asphalt edge.
   */
  stretchLine(kind, e) {
    const t = this.t;
    const a = sOfGrid(t, e.from), b = sOfGrid(t, e.to);
    if (a == null || b == null) return [];
    const idx = stretch(t, a, b);
    const sides = e.side === 'both' ? ['left', 'right'] : [e.side];
    const off = 3 / this.app.map.scale + (kind === 'runoff' ? 6 / this.app.map.scale : 0);
    return sides.map((side) => idx.map((i) => (side === 'left'
      ? [t.lex[i] + off * t.left_x[i], t.ley[i] + off * t.left_y[i]]
      : [t.rex[i] - off * t.left_x[i], t.rey[i] - off * t.left_y[i]])));
  }

  /**
   * An elevation edit's stretch along the lap's centreline as a frame
   * polyline: from its first point to its last, or (`blend`) a blend's
   * length beyond them either way.
   */
  elevationLine(e, blend) {
    const t = this.t;
    const ss = (e.points || []).map((p) => sOfGrid(t, p)).filter((v) => v != null);
    if (!ss.length) return [];
    const b = blend ? (Number.isFinite(e.blend) ? e.blend : 30) : 0;
    return stretch(t, ss[0] - b, ss[ss.length - 1] + b).map((i) => [t.x[i], t.y[i]]);
  }

  // ----- drawing -----

  /** Draws the edits (in CSS px, screen transform) and the draft. */
  draw(ctx) {
    const app = this.app, map = app.map, t = this.t;
    if (!t) return;
    const S = (g) => map.toScreen(...this.toFrame(g));
    const line = (pts, colour, width, dash, closed) => {
      if (pts.length < 1) return;
      ctx.beginPath();
      pts.forEach((p, k) => (k ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])));
      if (closed) ctx.closePath();
      ctx.setLineDash([]);
      ctx.lineWidth = width + 2.5;
      ctx.strokeStyle = 'rgba(10,12,14,0.75)';
      ctx.stroke();
      ctx.setLineDash(dash || []);
      ctx.lineWidth = width;
      ctx.strokeStyle = colour;
      ctx.stroke();
      ctx.setLineDash([]);
    };
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    if (app.show.edits) {
      const all = E.list(app.edits);
      if (app.edits.start) all.push({ kind: 'start', id: 'start', edit: app.edits.start });
      if (app.edits.pit_lane && app.edits.pit_lane.points) all.push({ kind: 'pit_lane', id: 'pit_lane', edit: app.edits.pit_lane });
      for (const x of all) {
        const e = x.edit;
        const sel = x.id === app.selected;
        const off = e.enabled === false;
        const col = editColour(x.kind, e);
        ctx.globalAlpha = off ? 0.45 : 1;
        const w = sel ? 3.5 : 2.5;
        const dash = off ? [5, 4] : null;
        let anchor = null;
        switch (x.kind) {
          case 'centreline': case 'edge': case 'pit_lane': {
            const pts = e.points.map(S);
            line(pts, col, w, dash);
            anchor = pts[0];
            break;
          }
          case 'barrier': {
            const pts = e.points.map(S);
            if (e.action === 'delete') {
              const [px, py] = pts[0];
              const r = Math.max(6, 2 * map.scale);
              ctx.beginPath(); ctx.arc(px, py, r, 0, Math.PI * 2);
              ctx.lineWidth = 2; ctx.strokeStyle = C.del; ctx.stroke();
              line([[px - 5, py - 5], [px + 5, py + 5]], C.del, 2);
              line([[px - 5, py + 5], [px + 5, py - 5]], C.del, 2);
            } else line(pts, col, w + 0.5, dash);
            anchor = pts[0];
            break;
          }
          case 'stand': {
            const pts = e.corners.map(S);
            ctx.beginPath();
            pts.forEach((p, k) => (k ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])));
            ctx.closePath();
            ctx.fillStyle = 'rgba(159, 176, 240, 0.22)';
            ctx.fill();
            line(pts, col, w - 0.5, dash, true);
            anchor = pts[0];
            break;
          }
          case 'elevation': {
            // Where it applies: the blend either side faint and wide, the
            // stretch between its points along the centreline, its points.
            const half = Math.max(4, 5.5 * map.scale);
            const wide = this.elevationLine(e, true).map((p) => map.toScreen(...p));
            ctx.globalAlpha = (off ? 0.45 : 1) * (sel ? 0.32 : 0.2);
            line(wide, col, 2 * half, null);
            ctx.globalAlpha = off ? 0.45 : 1;
            const core = this.elevationLine(e, false).map((p) => map.toScreen(...p));
            if (core.length > 1) line(core, col, sel ? 3.5 : 2.5, dash || [8, 4]);
            for (const g of e.points) {
              const [px, py] = S(g);
              ctx.beginPath(); ctx.arc(px, py, 4, 0, Math.PI * 2);
              ctx.fillStyle = col; ctx.fill();
              ctx.lineWidth = 1.5; ctx.strokeStyle = 'rgba(10,12,14,0.9)'; ctx.stroke();
            }
            anchor = S(e.points[0]);
            break;
          }
          case 'kerb': case 'runoff': {
            const lines = this.stretchLine(x.kind, e).map((pl) => pl.map((p) => map.toScreen(...p)));
            for (const pl of lines) line(pl, col, sel ? 6 : 5, e.action === 'delete' ? [2, 5] : dash);
            for (const g of [e.from, e.to]) {
              const [px, py] = S(g);
              ctx.beginPath(); ctx.arc(px, py, 3, 0, Math.PI * 2); ctx.fillStyle = col; ctx.fill();
            }
            anchor = lines.length && lines[0].length ? lines[0][Math.floor(lines[0].length / 2)] : S(e.from);
            break;
          }
          case 'start': {
            const l = sOfGrid(t, e.at);
            const i = stationAtS(t, l == null ? 0 : l);
            const a = map.toScreen(t.rex[i] - 4 * t.left_x[i], t.rey[i] - 4 * t.left_y[i]);
            const b = map.toScreen(t.lex[i] + 4 * t.left_x[i], t.ley[i] + 4 * t.left_y[i]);
            line([a, b], C.start, sel ? 4 : 3, [6, 3]);
            anchor = S(e.at);
            break;
          }
          default: break;
        }
        if (anchor && (sel || map.scale > 0.8)) {
          ctx.font = labelFont();
          ctx.textAlign = 'left'; ctx.textBaseline = 'bottom';
          ctx.lineWidth = 3; ctx.strokeStyle = 'rgba(10,12,14,0.85)';
          ctx.strokeText(x.id, anchor[0] + 6, anchor[1] - 4);
          ctx.fillStyle = sel ? '#ffffff' : col;
          ctx.fillText(x.id, anchor[0] + 6, anchor[1] - 4);
        }
        ctx.globalAlpha = 1;
        if (sel) this.drawHandles(ctx, x.kind, e);
      }
    }
    this.drawDraft(ctx);
  }

  drawHandles(ctx, kind, e) {
    const map = this.app.map;
    for (const hd of E.handles(kind, e)) {
      const g = E.handlePoint(e, hd);
      if (!g) continue;
      const [x, y] = map.toScreen(...this.toFrame(g));
      ctx.fillStyle = '#ffffff';
      ctx.strokeStyle = 'rgba(10,12,14,0.9)';
      ctx.lineWidth = 1.5;
      ctx.fillRect(x - 4, y - 4, 8, 8);
      ctx.strokeRect(x - 4, y - 4, 8, 8);
    }
  }

  drawDraft(ctx) {
    const d = this.draft, map = this.app.map, t = this.t;
    if (!d) return;
    if (d.points) {
      const pts = d.points.map((p) => map.toScreen(...p));
      if (this.cursor) pts.push(map.toScreen(...this.cursor));
      const col = this.tool === 'edge' ? (this.opts.side === 'left' ? C.left : C.right)
        : this.tool === 'barrier' ? (C.barrier[this.opts.barrierKind] || '#fff') : this.tool === 'stand' ? C.grandstand : '#ffffff';
      ctx.beginPath();
      pts.forEach((p, k) => (k ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])));
      if (this.tool === 'stand' && pts.length > 2) ctx.closePath();
      ctx.lineWidth = 4.5; ctx.strokeStyle = 'rgba(10,12,14,0.7)'; ctx.stroke();
      ctx.setLineDash([6, 4]); ctx.lineWidth = 2.5; ctx.strokeStyle = col; ctx.stroke(); ctx.setLineDash([]);
      for (const p of pts.slice(0, d.points.length)) {
        ctx.fillStyle = col; ctx.fillRect(p[0] - 3.5, p[1] - 3.5, 7, 7);
        ctx.strokeStyle = 'rgba(10,12,14,0.9)'; ctx.lineWidth = 1; ctx.strokeRect(p[0] - 3.5, p[1] - 3.5, 7, 7);
      }
    } else if (d.first && this.cursor) {
      const l = locate(t, this.cursor[0], this.cursor[1]);
      if (!l) return;
      const fake = { side: d.first.side, from: this.toGrid([t.x[d.first.i], t.y[d.first.i]]), to: this.toGrid([t.x[l.i], t.y[l.i]]) };
      const col = this.tool === 'kerb'
        ? (this.opts.kerbAction === 'delete' ? C.del : this.opts.kerbKind === 'flat' ? C.flat : C.raised)
        : (this.opts.runoffAction === 'delete' ? C.del : this.opts.runoffSurface === 'asphalt' ? C.paved : C.gravel);
      for (const pl of this.stretchLine(this.tool, fake)) {
        const pts = pl.map((p) => map.toScreen(...p));
        ctx.beginPath();
        pts.forEach((p, k) => (k ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])));
        ctx.lineWidth = 6; ctx.strokeStyle = col; ctx.globalAlpha = 0.75; ctx.stroke(); ctx.globalAlpha = 1;
      }
    }
  }

  // ----- hint next to the cursor -----

  hover(world, screen) {
    this.cursor = world;
    if (this.draft) this.app.requestRender();
    this.updateHint(screen);
  }

  updateHint(screen) {
    const el = this.hintEl;
    if (screen) this.lastScreen = screen;
    const s = this.lastScreen;
    const t = this.t;
    if (!s || !this.cursor || !t || this.tool === 'select') { el.hidden = true; return; }
    const l = locate(t, this.cursor[0], this.cursor[1]);
    let text = '', colour = '';
    switch (this.tool) {
      case 'edge': {
        const side = this.opts.side;
        colour = side === 'left' ? C.left : C.right;
        text = `${side} edge · offset ${l ? signed(l.offset) : '–'} m`;
        if (l && (side === 'left') !== (l.offset >= 0)) { text += ` · cursor is ${l.offset >= 0 ? 'left' : 'right'} of the centreline`; colour = C.del; }
        if (this.draft) text += ` · ${this.draft.points.length} pts`;
        break;
      }
      case 'kerb': case 'runoff': {
        const side = this.draft ? this.draft.first.side : this.stretchSide(this.tool, l ? l.offset : 0);
        colour = side === 'left' ? C.left : side === 'right' ? C.right : '#fff';
        text = this.draft ? `to s ${l ? l.s.toFixed(0) : '–'} · ${side}` : `from s ${l ? l.s.toFixed(0) : '–'} · ${side}`;
        break;
      }
      case 'barrier-delete': {
        let best = Infinity, kind = '';
        for (const b of t.raw.barriers || []) {
          const r = polylineDistance(b.points, this.cursor[0], this.cursor[1]);
          if (r.d < best) { best = r.d; kind = b.kind; }
        }
        text = best * this.app.map.scale <= 12 ? `delete ${kind.replace('_', ' ')} · ${best.toFixed(1)} m` : 'no barrier here';
        colour = best * this.app.map.scale <= 12 ? C.del : '';
        break;
      }
      case 'start': text = `start at s ${l ? l.s.toFixed(0) : '–'}`; break;
      case 'elevation': {
        const sel = this.app.selected && E.find(this.app.edits, this.app.selected);
        const into = sel && sel.kind === 'elevation' && sel.edit.what === this.opts.elevWhat ? `into ${sel.edit.id}` : `new ${this.opts.elevWhat} ${this.opts.elevMode}`;
        text = `${this.opts.elevWhat} point at s ${l ? l.s.toFixed(0) : '–'} · ${into}`;
        colour = C.edit.elevation;
        break;
      }
      case 'note': text = `note at s ${l ? l.s.toFixed(0) : '–'}`; break;
      default: text = `${this.tool}${this.draft ? ` · ${this.draft.points.length} pts` : ''}`; break;
    }
    el.textContent = text;
    el.style.color = colour || '';
    el.style.left = `${s[0] + 14}px`;
    el.style.top = `${s[1] + 12}px`;
    el.hidden = false;
  }

  flash(text) {
    const el = this.hintEl;
    el.textContent = text;
    el.style.color = C.del;
    el.hidden = false;
    clearTimeout(this.flashTimer);
    this.flashTimer = setTimeout(() => this.updateHint(), 1500);
  }
}
