// The cross-section panel (APE-412), beside the profiles in the bottom
// strip: across the lap at one station, the ground model (DTM) and the
// surface model (DSM) as lines, the built track's own surface filled by
// material (asphalt, lines, kerbs, verge, run-off, terrain), the edges,
// kerbs, barriers and pit lane marked, and the aerial photo's colours as
// a strip under it. It follows the shared cursor (a pinned station first)
// when "Follow" is on, else stays on its own station; with the chart
// focused the arrow keys step along the lap (1 m, Shift 10 m).
//
// Seen in the direction of travel: the left of the track on the left.

import { h, fill, num, signed, C } from './dom.js';
import { stationAtS } from './geometry.js';
import { MATERIAL_COLOURS, materialRuns, heightRange, surfaceAt, sampleAt, stepS } from './inspect-logic.js';

const PAD_L = 44, PAD_R = 10, PAD_T = 8, PHOTO_H = 12, AXIS_H = 16;
const HALVES = [10, 20, 40, 80];

export class Section {
  constructor(app) {
    this.app = app;
    this.wrap = document.getElementById('section-wrap');
    this.head = document.getElementById('section-head');
    this.canvas = document.getElementById('section-canvas');
    this.ctx = this.canvas.getContext('2d');
    this.on = app.store.get('sectionOn', false);
    this.follow = app.store.get('sectionFollow', true);
    this.half = app.store.get('sectionHalf', 20);
    this.s = null; // own station's s when not following
    this.data = null;
    this.error = null;
    this.hoverD = null;
    this.want = null; // the s last asked for
    this.inflight = null;
    this.pending = false;
    new ResizeObserver(() => this.resize()).observe(this.canvas);
    this.bind();
    app.on('cursor', () => this.update());
    app.on('geometry', () => { this.data = null; this.want = null; this.update(); });
    this.apply();
  }

  /** Shows or hides the panel. */
  toggle(force) {
    this.on = force ?? !this.on;
    this.app.store.set('sectionOn', this.on);
    this.apply();
  }

  apply() {
    this.wrap.hidden = !this.on;
    const b = document.getElementById('btn-section');
    if (b) b.classList.toggle('on', this.on);
    if (this.on) { this.resize(); this.update(); }
  }

  /** The s to show: the pinned station, the cursor, or its own. */
  target() {
    const app = this.app, t = app.primary;
    if (!t) return null;
    if (this.follow) {
      if (app.pinned != null && app.pinned < t.n) return t.s[app.pinned];
      if (app.cursor) return app.cursor.s;
    }
    return this.s ?? (app.cursor ? app.cursor.s : 0);
  }

  update() {
    if (!this.on || !this.app.track) return;
    const s = this.target();
    if (s == null) return;
    this.drawHead();
    const t = this.app.primary;
    const key = `${this.app.track.id}:${this.app.build}:${this.app.stamp[this.app.build]}:${this.half}:${stationAtS(t, s)}`;
    if (key === this.want) return;
    this.want = key;
    // One request at a time: when it returns, the latest target is asked.
    if (this.inflight) { this.queued = true; return; }
    this.fetch(s, key);
  }

  async fetch(s, key) {
    const app = this.app;
    this.inflight = key;
    try {
      const d = await app.api.section(app.track.id, app.build, s, this.half);
      if (this.inflight === key) { this.data = d; this.error = null; }
    } catch (e) {
      this.error = e.missing ? 'Cross-sections are not available on this server.' : e.message;
    }
    this.inflight = null;
    this.drawHead();
    this.requestRender();
    app.requestRender();
    if (this.queued) {
      this.queued = false;
      if (this.want !== key) { this.want = null; this.update(); }
    }
  }

  /** Steps the own station along the lap (and stops following). */
  step(ds) {
    const t = this.app.primary;
    if (!t) return;
    const from = this.data ? this.data.s : this.target() ?? 0;
    this.follow = false;
    this.app.store.set('sectionFollow', false);
    this.s = stepS(from, ds, t.length);
    this.app.setCursorS(this.s, 'section');
    this.update();
  }

  drawHead() {
    const d = this.data;
    const followBox = h('label', { title: 'Follow the cursor (or the pinned station)' },
      h('input', { type: 'checkbox', checked: this.follow, onchange: (ev) => {
        this.follow = ev.target.checked;
        this.app.store.set('sectionFollow', this.follow);
        if (!this.follow && this.data) this.s = this.data.s;
        this.update();
      } }), 'Follow');
    const halfSel = h('select', { title: 'Reach either side', onchange: (ev) => { this.half = +ev.target.value; this.app.store.set('sectionHalf', this.half); this.update(); } },
      HALVES.map((v) => h('option', { value: v, selected: v === this.half }, `±${v} m`)));
    const info = d ? `s ${num(d.s, 1)} · bank ${signed(d.bank_deg, 1)}° · ${num(2 * d.half_width, 2)} m wide` : this.error || 'Loading…';
    fill(this.head,
      h('span', { class: 'info', title: d ? `Cross-section at station ${d.station} of ${d.stations}; E ${d.at ? num(d.at[0], 2) : '–'} N ${d.at ? num(d.at[1], 2) : '–'}` : 'Cross-section' },
        h('span', { class: 'label' }, 'Section '), h('span', { class: 'mono muted' }, info)),
      h('span', { class: 'mono legend', style: { color: '#f0a35a' }, title: 'LiDAR ground model (DTM)' }, '— DTM'),
      h('span', { class: 'mono legend', style: { color: '#7fb7e6' }, title: 'LiDAR surface model (DSM: walls, trees, cars)' }, '‒ ‒ DSM'),
      followBox, halfSel,
      h('button', { class: 'small', title: 'Back 1 m (←, with the chart focused; Shift: 10 m)', onclick: () => this.step(-1) }, '◀'),
      h('button', { class: 'small', title: 'On 1 m (→)', onclick: () => this.step(1) }, '▶'));
  }

  resize() {
    const r = this.canvas.getBoundingClientRect();
    this.dpr = window.devicePixelRatio || 1;
    this.w = Math.max(1, r.width); this.h = Math.max(1, r.height);
    const W = Math.round(this.w * this.dpr), H = Math.round(this.h * this.dpr);
    if (this.canvas.width !== W || this.canvas.height !== H) { this.canvas.width = W; this.canvas.height = H; }
    this.requestRender();
  }

  requestRender() {
    if (this.pending || !this.on) return;
    this.pending = true;
    requestAnimationFrame(() => { this.pending = false; this.draw(); });
  }

  /** Screen x of an offset (left of the track on the left). */
  X(d) { const s = this.data; return PAD_L + ((s.half - d) / (2 * s.half)) * (this.w - PAD_L - PAD_R); }
  D(x) { const s = this.data; return s.half - ((x - PAD_L) / (this.w - PAD_L - PAD_R)) * 2 * s.half; }

  draw() {
    const ctx = this.ctx, dpr = this.dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const cs = getComputedStyle(document.documentElement);
    const fg = cs.getPropertyValue('--fg').trim(), fg2 = cs.getPropertyValue('--fg-2').trim(), fg3 = cs.getPropertyValue('--fg-3').trim();
    const line = cs.getPropertyValue('--line').trim(), bg = cs.getPropertyValue('--bg-2').trim();
    const mono = cs.getPropertyValue('--mono').trim() || 'monospace';
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, this.w, this.h);
    const sec = this.data;
    if (!sec) return;
    const n = sec.surface.length;
    const plotB = this.h - AXIS_H - PHOTO_H - 4;
    const [lo, hi] = heightRange(sec);
    const Y = (z) => plotB - ((z - lo) / (hi - lo)) * (plotB - PAD_T);
    const xs = sec.surface.map((_, i) => this.X(sec.from + i * sec.step));
    // Grid: heights every so many metres.
    ctx.font = `10px ${mono}`;
    ctx.fillStyle = fg3; ctx.strokeStyle = line; ctx.lineWidth = 1;
    const span = hi - lo;
    const zStep = [0.1, 0.2, 0.25, 0.5, 1, 2, 5, 10].find((v) => (v / span) * (plotB - PAD_T) >= 22) || 10;
    ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    ctx.beginPath();
    for (let z = Math.ceil(lo / zStep) * zStep; z <= hi; z += zStep) {
      const y = Math.round(Y(z)) + 0.5;
      ctx.moveTo(PAD_L, y); ctx.lineTo(this.w - PAD_R, y);
      ctx.fillText(num(z, zStep < 1 ? (zStep < 0.25 ? 1 : 2) : 0), PAD_L - 4, y);
    }
    ctx.stroke();
    ctx.save();
    ctx.beginPath(); ctx.rect(PAD_L, PAD_T - 2, this.w - PAD_L - PAD_R, plotB - PAD_T + 2); ctx.clip();
    // The built surface, filled down to the bottom by material.
    for (const r of materialRuns(sec.material)) {
      const a = Math.max(0, r.from - 1), b = r.to;
      ctx.beginPath();
      // Half a sample either side, so neighbouring runs meet.
      const xa = (xs[a] + xs[r.from]) / 2, xb = r.to + 1 < n ? (xs[b] + xs[b + 1]) / 2 : xs[b];
      ctx.moveTo(xa, plotB);
      ctx.lineTo(xa, Y(r.from > 0 ? (sec.surface[a] + sec.surface[r.from]) / 2 : sec.surface[r.from]));
      for (let i = r.from; i <= b; i++) ctx.lineTo(xs[i], Y(sec.surface[i]));
      ctx.lineTo(xb, Y(r.to + 1 < n ? (sec.surface[b] + sec.surface[b + 1]) / 2 : sec.surface[b]));
      ctx.lineTo(xb, plotB);
      ctx.closePath();
      ctx.fillStyle = MATERIAL_COLOURS[r.material] || '#666';
      ctx.globalAlpha = r.material === 'terrain' ? 0.55 : 0.9;
      ctx.fill();
    }
    ctx.globalAlpha = 1;
    // Its top line.
    ctx.beginPath();
    for (let i = 0; i < n; i++) (i ? ctx.lineTo(xs[i], Y(sec.surface[i])) : ctx.moveTo(xs[i], Y(sec.surface[i])));
    ctx.strokeStyle = 'rgba(240,240,240,0.55)'; ctx.lineWidth = 1; ctx.stroke();
    // The LiDAR: ground (solid) and surface (dashed) models.
    const series = (vals, colour, dash, width) => {
      if (!vals) return;
      ctx.beginPath();
      let pen = false;
      for (let i = 0; i < n; i++) {
        const v = vals[i];
        if (v == null) { pen = false; continue; }
        if (pen) ctx.lineTo(xs[i], Y(v)); else ctx.moveTo(xs[i], Y(v));
        pen = true;
      }
      ctx.setLineDash(dash); ctx.strokeStyle = colour; ctx.lineWidth = width; ctx.stroke(); ctx.setLineDash([]);
    };
    series(sec.dsm, '#7fb7e6', [4, 3], 1.2);
    series(sec.dtm, '#f0a35a', [], 1.6);
    // Barriers: a post from the surface to their height.
    for (const b of sec.barriers || []) {
      const x = this.X(b.offset), z = surfaceAt(sec, b.offset) ?? lo;
      ctx.strokeStyle = C.barrier[b.kind] || '#ddd';
      ctx.lineWidth = b.solid ? 3 : 1.5;
      ctx.setLineDash(b.solid ? [] : [3, 2]);
      ctx.beginPath(); ctx.moveTo(x, Y(z)); ctx.lineTo(x, Y(z + b.height)); ctx.stroke();
      ctx.setLineDash([]);
    }
    ctx.restore();
    // Marks: edges, kerb outer edges, pit lane, verge; labels at the top.
    const mark = (d, colour, label, dash = []) => {
      if (d == null || Math.abs(d) > sec.half) return;
      const x = Math.round(this.X(d)) + 0.5;
      ctx.strokeStyle = colour; ctx.lineWidth = 1; ctx.setLineDash(dash);
      ctx.beginPath(); ctx.moveTo(x, PAD_T); ctx.lineTo(x, plotB); ctx.stroke(); ctx.setLineDash([]);
      if (label) { ctx.fillStyle = colour; ctx.textAlign = 'center'; ctx.textBaseline = 'top'; ctx.fillText(label, x, 0); }
    };
    ctx.font = `9px ${mono}`;
    mark(sec.edges[1], C.left, 'L');
    mark(sec.edges[0], C.right, 'R');
    for (const k of sec.kerbs || []) if (k.kind) mark(k.outer, k.kind === 'flat' ? C.flat : C.raised, null, [2, 2]);
    for (const p of (sec.pit && sec.pit.edges) || []) mark(p, C.pit, 'pit', [5, 3]);
    // The photo's colours under the chart.
    const py = plotB + 3;
    if (sec.photo) {
      for (let i = 0; i < n; i++) {
        const c = sec.photo[i];
        if (!c) continue;
        const xa = i ? (xs[i - 1] + xs[i]) / 2 : xs[i], xb = i + 1 < n ? (xs[i] + xs[i + 1]) / 2 : xs[i];
        ctx.fillStyle = `rgb(${c[0]},${c[1]},${c[2]})`;
        ctx.fillRect(Math.min(xa, xb), py, Math.abs(xb - xa) + 0.6, PHOTO_H);
      }
    } else {
      ctx.fillStyle = fg3; ctx.textAlign = 'left'; ctx.textBaseline = 'top';
      ctx.fillText('no aerial photo', PAD_L, py);
    }
    // Offset axis (left positive, on the left).
    ctx.fillStyle = fg3; ctx.font = `10px ${mono}`; ctx.textBaseline = 'top'; ctx.textAlign = 'center';
    const ax = py + PHOTO_H + 2;
    const oStep = [1, 2, 5, 10, 20].find((v) => (v / (2 * sec.half)) * (this.w - PAD_L - PAD_R) >= 40) || 20;
    for (let d = -Math.floor(sec.half / oStep) * oStep; d <= sec.half; d += oStep) ctx.fillText(d === 0 ? '0' : `${d > 0 ? 'L' : 'R'}${Math.abs(d)}`, this.X(d), ax);
    ctx.textAlign = 'left';
    ctx.fillText('z [m]', 2, ax);
    // How much taller than wide the chart draws it.
    const exaggeration = ((plotB - PAD_T) / (hi - lo)) / ((this.w - PAD_L - PAD_R) / (2 * sec.half));
    ctx.textAlign = 'right'; ctx.textBaseline = 'bottom';
    ctx.fillText(`heights ×${num(exaggeration, 1)}`, this.w - PAD_R - 2, plotB - 2);
    ctx.textBaseline = 'top';
    // The hover readout.
    ctx.textBaseline = 'top'; ctx.font = `10px ${mono}`;
    if (this.hoverD != null) {
      const i = sampleAt(sec, this.hoverD);
      const x = Math.round(xs[i]) + 0.5;
      ctx.strokeStyle = fg2; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(x, PAD_T); ctx.lineTo(x, plotB); ctx.stroke();
      const d = sec.from + i * sec.step;
      const parts = [`${d >= 0 ? 'L' : 'R'} ${num(Math.abs(d), 2)} m`, `${sec.material[i]} ${num(sec.surface[i], 2)}`];
      if (sec.dtm && sec.dtm[i] != null) parts.push(`DTM ${num(sec.dtm[i], 2)}`);
      if (sec.dsm && sec.dsm[i] != null) parts.push(`DSM ${num(sec.dsm[i], 2)}`);
      if (sec.dtm && sec.dtm[i] != null) parts.push(`Δ ${signed(sec.surface[i] - sec.dtm[i], 2)}`);
      ctx.fillStyle = fg; ctx.textAlign = 'left';
      ctx.fillText(parts.join('  '), PAD_L + 4, PAD_T);
    }
  }

  /** The section's line across the map (screen space), with its left end marked. */
  drawOnMap(ctx, map) {
    const sec = this.data, t = this.app.primary;
    if (!this.on || !sec || !t || sec.build !== this.app.build) return;
    const i = sec.station;
    if (i == null || i >= t.n) return;
    const [lx, ly] = sec.left;
    const a = map.toScreen(t.x[i] - sec.half * lx, t.y[i] - sec.half * ly);
    const b = map.toScreen(t.x[i] + sec.half * lx, t.y[i] + sec.half * ly);
    ctx.save();
    ctx.lineWidth = 3; ctx.strokeStyle = 'rgba(10,12,14,0.7)';
    ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
    ctx.lineWidth = 1.5; ctx.strokeStyle = '#f0a35a'; ctx.setLineDash([6, 4]);
    ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = '#f0a35a'; ctx.font = '11px sans-serif'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.fillText('L', b[0] + (b[0] - a[0]) * 0.04, b[1] + (b[1] - a[1]) * 0.04);
    ctx.restore();
  }

  bind() {
    const c = this.canvas;
    c.addEventListener('pointermove', (ev) => {
      if (!this.data) return;
      const r = c.getBoundingClientRect();
      const x = ev.clientX - r.left;
      this.hoverD = x >= PAD_L && x <= this.w - PAD_R ? this.D(x) : null;
      this.requestRender();
    });
    c.addEventListener('pointerleave', () => { this.hoverD = null; this.requestRender(); });
    c.addEventListener('pointerdown', () => c.focus());
    c.addEventListener('keydown', (ev) => {
      const ds = ev.shiftKey ? 10 : 1;
      if (ev.key === 'ArrowLeft' || ev.key === 'ArrowDown') this.step(-ds);
      else if (ev.key === 'ArrowRight' || ev.key === 'ArrowUp') this.step(ds);
      else return;
      ev.preventDefault();
      ev.stopPropagation();
    });
  }
}
