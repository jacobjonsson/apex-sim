// Profiles along the lap under the map: elevation, width, bank, curvature
// (and the preview's width minus the current's when there is a preview),
// with kerb and run-off bands, a shared s cursor and its own s zoom.
// Each pixel column draws the min-max of its stations, so the whole lap is
// a few thousand line segments.
//
// Elevation edits (APE-424): on the current build the Elevation and Bank
// rows show the profile with the edits applied as they stand (before any
// build) over the measured one (dashed); with a preview and no edits to
// apply, the other build's dashed. The edits' points are handles on those
// rows: drag one up or down for its value or sideways along the lap (the
// first few pixels choose which), right-click removes it; with the
// Elevation tool a click on a row adds one.

import { stationAtS, widthDifference, radiusText, sOfGrid } from './geometry.js';
import { C, num, signed } from './dom.js';
import * as E from './edits.js';
import * as Ev from './elevation.js';

const GUTTER_L = 132;
const GUTTER_R = 54;
const AXIS_H = 16;
const BAND_H = 8;

export class Profiles {
  constructor(canvas, app) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.app = app;
    this.s0 = 0; this.s1 = 1;
    this.full = true;
    this.cache = null; // per track: derived series
    this.pending = false;
    this.drag = null;
    this.rowGeom = {}; // row key -> {top, bottom, lo, hi} as last drawn
    this.frozen = null; // row ranges held while a handle is dragged
    this.handles = []; // [{id, index, row, x, y}] as last drawn
    this.readout = document.getElementById('profile-readout');
    new ResizeObserver(() => this.resize()).observe(canvas);
    this.bind();
    this.resize();
  }

  resize() {
    const r = this.canvas.getBoundingClientRect();
    this.dpr = window.devicePixelRatio || 1;
    this.w = Math.max(1, r.width); this.h = Math.max(1, r.height);
    const W = Math.round(this.w * this.dpr), H = Math.round(this.h * this.dpr);
    if (this.canvas.width !== W || this.canvas.height !== H) { this.canvas.width = W; this.canvas.height = H; }
    this.requestRender();
  }

  /** Whole lap. */
  reset() {
    const t = this.app.primary;
    this.s0 = 0; this.s1 = t ? t.length : 1;
    this.full = true;
    this.requestRender();
  }

  /** Recompute the series (new geometry or preview). */
  invalidate() {
    this.cache = null;
    const t = this.app.primary;
    if (t && (this.full || this.s1 > t.length)) { this.s0 = 0; this.s1 = t.length; }
    this.requestRender();
  }

  series() {
    const t = this.app.primary;
    if (!t) return null;
    const cur = this.app.geo.current, prev = this.app.geo.preview;
    const live = t === cur ? this.app.elevation() : null;
    const key = `${t.build}:${t.n}:${cur ? cur.n : 0}:${prev ? prev.n : 0}:${JSON.stringify(this.app.edits.elevation || [])}`;
    if (this.cache && this.cache.key === key && this.cache.t === t && this.cache.findings === this.app.findingsBand) return this.cache;
    const width = new Float64Array(t.n), curv = new Float64Array(t.n);
    for (let i = 0; i < t.n; i++) { width[i] = 2 * t.half_width[i]; curv[i] = t.curvature[i] * 1000; }
    // Height and bank: edited live over the measured, or against the
    // other build (each at the shown build's s).
    const other = !live && cur && prev ? (t === cur ? prev : cur) : null;
    const at = (o, col) => {
      const out = new Float64Array(t.n);
      const dz = col === 'z' ? (o.origin[2] || 0) - (t.origin[2] || 0) : 0;
      for (let i = 0; i < t.n; i++) out[i] = Ev.valueAt(o, o[col], t.s[i]) + dz;
      return out;
    };
    const zRow = { key: 'z', label: 'Elevation', unit: 'm', data: live ? live.z : t.z, d: 2, what: 'height' };
    const bankRow = { key: 'bank', label: 'Bank', unit: '°', data: live ? live.bank : t.bank_deg, d: 2, what: 'bank' };
    if (live) {
      zRow.base = t.z; bankRow.base = t.bank_deg;
      zRow.baseLabel = bankRow.baseLabel = 'measured';
    } else if (other) {
      zRow.base = at(other, 'z'); bankRow.base = at(other, 'bank_deg');
      zRow.baseLabel = bankRow.baseLabel = other === prev ? 'preview' : 'current';
    }
    const rows = [
      zRow,
      { key: 'width', label: 'Width', unit: 'm', data: width, d: 2 },
      bankRow,
      { key: 'curv', label: 'Curvature', unit: '1/km', data: curv, d: 1, zero: true },
    ];
    if (cur && prev) {
      // Per station of the shown build: the other build at the same s.
      const diff = t === prev ? widthDifference(prev, cur).map((v) => -v) : widthDifference(cur, prev);
      rows.push({ key: 'dw', label: 'Width, preview − current', unit: 'm', data: diff, d: 2, zero: true, diverging: true });
    }
    const bands = [
      { label: 'Kerb left', codes: t.kerb_left, colours: [null, C.raised, C.flat] },
      { label: 'Kerb right', codes: t.kerb_right, colours: [null, C.raised, C.flat] },
      { label: 'Run-off left', codes: t.runoff_left, colours: [null, C.gravel, C.paved] },
      { label: 'Run-off right', codes: t.runoff_right, colours: [null, C.gravel, C.paved] },
    ];
    // The findings over the lap, worst severity per station (APE-412).
    const fb = this.app.findingsBand;
    if (fb && fb.length === t.n) bands.push({ label: 'Findings', codes: fb, colours: [null, '#7f9fc4', '#d9aa3c', '#e06a5f'] });
    this.cache = { key, t, rows, bands, findings: fb };
    return this.cache;
  }

  requestRender() {
    if (this.pending) return;
    this.pending = true;
    requestAnimationFrame(() => { this.pending = false; this.draw(); });
  }

  sToX(s) { return GUTTER_L + ((s - this.s0) / (this.s1 - this.s0)) * (this.w - GUTTER_L - GUTTER_R); }
  xToS(x) { return this.s0 + ((x - GUTTER_L) / (this.w - GUTTER_L - GUTTER_R)) * (this.s1 - this.s0); }

  layout(nRows, nBands = 4) {
    const bandsH = nBands * (BAND_H + 3) + 4;
    const plotH = Math.max(20, this.h - AXIS_H - bandsH - 4);
    const rowH = plotH / nRows;
    return { rowH, bandsTop: 2 + plotH + 2, axisTop: this.h - AXIS_H };
  }

  draw() {
    const ctx = this.ctx, dpr = this.dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const cs = getComputedStyle(document.documentElement);
    const fg = cs.getPropertyValue('--fg').trim(), fg2 = cs.getPropertyValue('--fg-2').trim(), fg3 = cs.getPropertyValue('--fg-3').trim();
    const line = cs.getPropertyValue('--line').trim(), bg = cs.getPropertyValue('--bg-2').trim();
    const mono = cs.getPropertyValue('--mono').trim() || 'monospace';
    const sans = cs.getPropertyValue('--sans').trim() || 'sans-serif';
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, this.w, this.h);
    const S = this.series();
    if (!S) return;
    const t = S.t;
    const { rows, bands } = S;
    const L = this.layout(rows.length, bands.length);
    const plotR = this.w - GUTTER_R;
    const i0 = Math.max(0, stationAtS(t, this.s0) - 1);
    const i1 = this.s1 >= t.length - 0.5 ? t.n - 1 : Math.min(t.n - 1, stationAtS(t, this.s1) + 1);
    const cursorS = this.app.cursor ? this.app.cursor.s : null;
    const ci = cursorS == null ? -1 : stationAtS(t, cursorS);

    // Selected edit's stretch, sectors.
    const sel = this.app.selectedRange();
    ctx.fillStyle = 'rgba(127, 159, 196, 0.16)';
    if (sel) {
      const segs = sel[1] >= sel[0] ? [[sel[0], sel[1]]] : [[sel[0], t.length], [0, sel[1]]];
      for (const [a, b] of segs) {
        const xa = Math.max(GUTTER_L, this.sToX(a)), xb = Math.min(plotR, this.sToX(b));
        if (xb > xa) ctx.fillRect(xa, 0, Math.max(1, xb - xa), L.axisTop);
      }
    }
    ctx.strokeStyle = C.sector;
    ctx.globalAlpha = 0.5;
    ctx.beginPath();
    for (const s of t.raw.sectors || []) {
      const x = Math.round(this.sToX(s)) + 0.5;
      if (x >= GUTTER_L && x <= plotR) { ctx.moveTo(x, 0); ctx.lineTo(x, L.axisTop); }
    }
    ctx.stroke();
    ctx.globalAlpha = 1;

    this.handles = [];
    rows.forEach((row, k) => {
      const top = 2 + k * L.rowH, bottom = top + L.rowH - 4;
      let lo = Infinity, hi = -Infinity;
      for (let i = i0; i <= i1; i++) { const v = row.data[i]; if (v < lo) lo = v; if (v > hi) hi = v; }
      if (row.base) for (let i = i0; i <= i1; i++) { const v = row.base[i]; if (v < lo) lo = v; if (v > hi) hi = v; }
      if (row.zero) { const m = Math.max(Math.abs(lo), Math.abs(hi), 1e-3); lo = -m; hi = m; }
      if (!(hi > lo)) { hi = lo + 1; lo -= 0; }
      let pad = (hi - lo) * 0.08;
      lo -= pad; hi += pad;
      // While a handle is dragged its row's scale holds still.
      if (this.frozen && this.frozen[row.key]) ({ lo, hi, pad } = this.frozen[row.key]);
      this.rowGeom[row.key] = { top, bottom, lo, hi, pad };
      const Y = (v) => bottom - ((v - lo) / (hi - lo)) * (bottom - top);
      // Frame and zero line.
      ctx.strokeStyle = line;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(GUTTER_L, Math.round(bottom + 2) + 0.5); ctx.lineTo(plotR, Math.round(bottom + 2) + 0.5);
      if (row.zero) { const y0 = Math.round(Y(0)) + 0.5; ctx.moveTo(GUTTER_L, y0); ctx.lineTo(plotR, y0); }
      ctx.stroke();
      // The series: min-max per pixel column (the base dashed under it).
      ctx.save();
      ctx.beginPath();
      ctx.rect(GUTTER_L, top - 1, plotR - GUTTER_L, bottom - top + 2);
      ctx.clip();
      const span = i1 - i0;
      const cols = plotR - GUTTER_L;
      const trace = (data) => {
        ctx.beginPath();
        if (span <= cols * 1.5) {
          for (let i = i0; i <= i1; i++) {
            const x = this.sToX(t.s[i]), y = Y(data[i]);
            if (i === i0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
          }
        } else {
          let i = i0;
          for (let c = 0; c <= cols; c++) {
            const sEnd = this.xToS(GUTTER_L + c + 1);
            let mn = Infinity, mx = -Infinity;
            while (i <= i1 && t.s[i] < sEnd) { const v = data[i]; if (v < mn) mn = v; if (v > mx) mx = v; i++; }
            if (mn === Infinity) continue;
            const x = GUTTER_L + c + 0.5;
            if (c === 0) ctx.moveTo(x, Y(mn)); else ctx.lineTo(x, Y(mn));
            if (mx !== mn) ctx.lineTo(x, Y(mx));
          }
        }
      };
      let differs = false;
      if (row.base) {
        for (let i = i0; i <= i1 && !differs; i++) differs = Math.abs(row.base[i] - row.data[i]) > 1e-6;
        if (differs) {
          trace(row.base);
          ctx.setLineDash([4, 3]);
          ctx.strokeStyle = fg3;
          ctx.lineWidth = 1;
          ctx.stroke();
          ctx.setLineDash([]);
        }
      }
      trace(row.data);
      ctx.strokeStyle = row.diverging ? C.diffPos : differs && row.baseLabel === 'measured' ? C.edit.elevation : fg;
      ctx.lineWidth = 1.2;
      ctx.stroke();
      if (row.what) this.drawHandles(ctx, t, row, Y, plotR);
      ctx.restore();
      if (differs) {
        // What the dashed line is: in the plot's top right corner.
        ctx.font = `10px ${sans}`;
        const text = `dashed: ${row.baseLabel}`;
        const w = ctx.measureText(text).width;
        ctx.fillStyle = bg;
        ctx.globalAlpha = 0.85;
        ctx.fillRect(plotR - w - 8, top, w + 6, 12);
        ctx.globalAlpha = 1;
        ctx.fillStyle = fg3;
        ctx.textAlign = 'right'; ctx.textBaseline = 'top';
        ctx.fillText(text, plotR - 5, top + 1);
      }
      // Labels: name, value at the cursor, range.
      // Two lines when the row is tall enough, else the value beside the name.
      const twoLines = L.rowH >= 34;
      const shortLabel = row.key === 'dw' && !twoLines ? 'Δ width' : row.label;
      ctx.font = `12px ${sans}`;
      ctx.textAlign = 'left'; ctx.textBaseline = 'top';
      ctx.fillStyle = fg2;
      const labelW = ctx.measureText(twoLines ? row.label : shortLabel).width;
      ctx.fillText(twoLines ? row.label : shortLabel, 8, top);
      ctx.font = `11px ${mono}`;
      if (ci >= 0) {
        ctx.fillStyle = fg;
        const v = row.data[ci];
        const value = row.zero ? signed(v, row.d) : num(v, row.d);
        let text = `${value} ${row.unit}`;
        if (twoLines) ctx.fillText(text, 8, top + 15);
        else {
          // Beside the name: the unit goes first if they would touch.
          if (8 + labelW + 6 > GUTTER_L - 6 - ctx.measureText(text).width) text = value;
          ctx.textAlign = 'right'; ctx.fillText(text, GUTTER_L - 6, top + 1);
        }
      }
      ctx.fillStyle = fg3;
      ctx.font = `10px ${mono}`;
      ctx.textAlign = 'left';
      ctx.fillText(num(hi - pad, row.d), plotR + 4, top);
      ctx.textBaseline = 'bottom';
      ctx.fillText(num(lo + pad, row.d), plotR + 4, bottom + 2);
    });

    // Kerb and run-off bands.
    ctx.font = `9px ${sans}`;
    ctx.textBaseline = 'middle';
    bands.forEach((b, k) => {
      const y = L.bandsTop + k * (BAND_H + 3);
      ctx.fillStyle = fg3;
      ctx.textAlign = 'right';
      ctx.fillText(b.label, GUTTER_L - 6, y + BAND_H / 2);
      ctx.fillStyle = line;
      ctx.fillRect(GUTTER_L, y + BAND_H / 2 - 0.5, plotR - GUTTER_L, 1);
      let i = i0;
      while (i <= i1) {
        const code = b.codes[i];
        let j = i;
        while (j + 1 <= i1 && b.codes[j + 1] === code) j++;
        if (code && b.colours[code]) {
          const xa = Math.max(GUTTER_L, this.sToX(t.s[i])), xb = Math.min(plotR, this.sToX(t.s[j] + 1));
          ctx.fillStyle = b.colours[code];
          ctx.fillRect(xa, y, Math.max(1, xb - xa), BAND_H);
        }
        i = j + 1;
      }
    });

    // s axis.
    ctx.fillStyle = fg3;
    ctx.font = `10px ${mono}`;
    ctx.textAlign = 'center'; ctx.textBaseline = 'top';
    const span = this.s1 - this.s0;
    const step = [10, 25, 50, 100, 250, 500, 1000].find((v) => (v / span) * (plotR - GUTTER_L) >= 60) || 1000;
    ctx.strokeStyle = line;
    ctx.beginPath();
    for (let s = Math.ceil(this.s0 / step) * step; s <= this.s1; s += step) {
      const x = Math.round(this.sToX(s)) + 0.5;
      ctx.moveTo(x, L.axisTop); ctx.lineTo(x, L.axisTop + 3);
      ctx.fillText(`${s}`, x, L.axisTop + 3);
    }
    ctx.stroke();
    ctx.textAlign = 'right';
    ctx.fillText('s [m]', GUTTER_L - 6, L.axisTop + 3);

    // The cursor.
    if (cursorS != null && cursorS >= this.s0 && cursorS <= this.s1) {
      const x = Math.round(this.sToX(cursorS)) + 0.5;
      ctx.strokeStyle = this.app.cursor.src === 'profile' ? fg : C.accent;
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, L.axisTop); ctx.stroke();
    }
    if (ci >= 0) {
      let text = `s ${num(t.s[ci], 1)} m · ${radiusText(t.curvature[ci])}`;
      const zr = rows[0];
      if (zr.base && Math.abs(zr.base[ci] - zr.data[ci]) > 5e-4) text += ` · height ${signed(zr.data[ci] - zr.base[ci], 2)} m against ${zr.baseLabel}`;
      const br = rows[2];
      if (br.base && Math.abs(br.base[ci] - br.data[ci]) > 5e-3) text += ` · bank ${signed(br.data[ci] - br.base[ci], 2)}° against ${br.baseLabel}`;
      this.readout.textContent = text;
    } else this.readout.textContent = '';
  }

  /** The elevation edits' points on their row (height or bank), as handles. */
  drawHandles(ctx, t, row, Y, plotR) {
    const app = this.app;
    for (const e of app.edits.elevation || []) {
      if (e.what !== row.what) continue;
      const sel = e.id === app.selected;
      e.points.forEach((p, index) => {
        const s = sOfGrid(t, p);
        if (s == null) return;
        const x = this.sToX(s);
        if (x < GUTTER_L - 4 || x > plotR + 4) return;
        const v = this.handleValue(t, e, p, s, row);
        const y = Y(v);
        this.handles.push({ id: e.id, index, row: row.key, x, y });
        const r = sel ? 4.5 : 3.5;
        ctx.globalAlpha = e.enabled === false ? 0.5 : 1;
        ctx.fillStyle = sel ? C.edit.elevation : '#f2f2f2';
        ctx.strokeStyle = 'rgba(10,12,14,0.9)';
        ctx.lineWidth = 1.5;
        ctx.fillRect(x - r, y - r, 2 * r, 2 * r);
        ctx.strokeRect(x - r, y - r, 2 * r, 2 * r);
        ctx.globalAlpha = 1;
      });
    }
  }

  /** Where a point sits on its row (the row's units: frame height or bank). */
  handleValue(t, e, p, s, row) {
    if (e.mode === 'set') return e.what === 'bank' ? p[2] : p[2] - (t.origin[2] || 0);
    return Ev.valueAt(t, row.data, s);
  }

  /** The handle under a CSS px point, or null. */
  handleAt(x, y) {
    let best = null, bd = 7;
    for (const hd of this.handles) {
      const d = Math.hypot(hd.x - x, hd.y - y);
      if (d < bd) { bd = d; best = hd; }
    }
    return best;
  }

  /** The row (key) a CSS px point is in, and its value there, or null. */
  rowAt(y) {
    for (const [key, g] of Object.entries(this.rowGeom)) {
      if (y >= g.top - 2 && y <= g.bottom + 2) return { key, value: g.lo + ((g.bottom - y) / (g.bottom - g.top)) * (g.hi - g.lo) };
    }
    return null;
  }

  /** A row value (frame height or bank) as an edit point's value at s. */
  pointValue(t, e, s, v) {
    if (e.mode === 'set') return Ev.roundValue(e.what, e.what === 'bank' ? v : v + (t.origin[2] || 0));
    // A shift: what the row shows less the measured profile there.
    const measured = e.what === 'bank' ? Ev.valueAt(t, t.bank_deg, s) : Ev.valueAt(t, t.z, s);
    return Ev.roundValue(e.what, v - measured);
  }

  /** Drags a handle to (x, y): its value (vertical) or place on the lap (sideways). */
  dragHandle(x, y) {
    const d = this.drag, app = this.app, t = app.primary;
    const f = E.find(app.edits, d.id);
    if (!f || !t) return;
    const e = f.edit;
    if (!d.axis) {
      if (Math.hypot(x - d.x0, y - d.y0) < 4) return;
      d.axis = Math.abs(y - d.y0) >= Math.abs(x - d.x0) ? 'y' : 'x';
      app.beginChange();
    }
    const p = e.points[d.index];
    if (d.axis === 'y') {
      const g = this.rowGeom[d.row];
      const v = g.lo + ((g.bottom - y) / (g.bottom - g.top)) * (g.hi - g.lo);
      p[2] = this.pointValue(t, e, sOfGrid(t, p), v);
    } else {
      // Along the lap; not past its neighbours (the points stay in
      // driving order, apart).
      const L = t.length;
      const s = ((this.xToS(x) % L) + L) % L;
      const ss = e.points.map((q) => sOfGrid(t, q));
      ss[d.index] = s;
      if (!Ev.inOrder(ss, L, Number.isFinite(e.blend) ? e.blend : Ev.DEFAULT_BLEND)) return;
      const [gx, gy] = Ev.gridAtS(t, s);
      p[0] = gx; p[1] = gy;
      app.setCursorS(s, 'profile');
    }
    app.changed(false);
    this.cache = null;
    this.requestRender();
  }

  bind() {
    const c = this.canvas;
    const sAt = (ev) => {
      const r = c.getBoundingClientRect();
      return { x: ev.clientX - r.left, s: this.xToS(ev.clientX - r.left) };
    };
    const yAt = (ev) => ev.clientY - c.getBoundingClientRect().top;
    c.addEventListener('pointerdown', (ev) => {
      const { x } = sAt(ev);
      const y = yAt(ev);
      if (ev.button !== 0) return;
      const hd = this.app.editsAvailable ? this.handleAt(x, y) : null;
      if (hd) {
        // A handle: drag it (its row's scale held still meanwhile).
        this.frozen = Object.fromEntries(Object.entries(this.rowGeom).map(([k, g]) => [k, { lo: g.lo, hi: g.hi, pad: g.pad }]));
        this.drag = { handle: true, id: hd.id, index: hd.index, row: hd.row, x0: x, y0: y, axis: null, pointer: ev.pointerId };
        if (this.app.selected !== hd.id) this.app.select(hd.id);
      } else {
        this.drag = { x, y, moved: 0, id: ev.pointerId };
      }
      c.setPointerCapture(ev.pointerId);
    });
    c.addEventListener('contextmenu', (ev) => {
      const r = c.getBoundingClientRect();
      const hd = this.handleAt(ev.clientX - r.left, ev.clientY - r.top);
      if (!hd) return;
      ev.preventDefault();
      const f = E.find(this.app.edits, hd.id);
      if (!f) return;
      if (f.edit.points.length <= 1) { this.app.banner(`${hd.id} needs a point: Delete (with it selected) removes the edit`, [], 3000); return; }
      this.app.change(`remove a point of ${hd.id}`, (e) => { E.find(e, hd.id).edit.points.splice(hd.index, 1); });
      this.app.select(hd.id);
    });
    c.addEventListener('pointermove', (ev) => {
      const { x, s } = sAt(ev);
      const t = this.app.primary;
      if (!t) return;
      if (this.drag && this.drag.handle) {
        if (this.drag.pointer === ev.pointerId) this.dragHandle(x, yAt(ev));
        return;
      }
      c.style.cursor = this.handleAt(x, yAt(ev)) ? 'grab' : this.app.tools.tool === 'elevation' && this.rowAt(yAt(ev)) ? 'crosshair' : '';
      if (this.drag && this.drag.id === ev.pointerId) {
        const dx = x - this.drag.x;
        this.drag.moved += Math.abs(dx);
        if (this.drag.moved > 3) {
          const ds = (dx / (this.w - GUTTER_L - GUTTER_R)) * (this.s1 - this.s0);
          this.window(this.s0 - ds, this.s1 - ds);
        }
        this.drag.x = x;
      }
      if (x >= GUTTER_L && x <= this.w - GUTTER_R) this.app.setCursorS(Math.max(0, Math.min(t.length, s)), 'profile');
    });
    c.addEventListener('pointerup', (ev) => {
      const d = this.drag;
      this.drag = null;
      if (d && d.handle) {
        this.frozen = null;
        if (d.axis) this.app.changed(true);
        this.cache = null;
        this.requestRender();
        return;
      }
      if (d && d.moved <= 3) {
        const { x, s } = sAt(ev);
        if (x < GUTTER_L || x > this.w - GUTTER_R) return;
        // The Elevation tool: a click on the Elevation or Bank row adds a
        // point there, at the value clicked.
        const row = this.app.tools.tool === 'elevation' && this.app.editsAvailable ? this.rowAt(yAt(ev)) : null;
        const t = this.app.primary;
        if (row && (row.key === 'z' || row.key === 'bank') && t) {
          const what = row.key === 'z' ? 'height' : 'bank';
          const sel = this.app.selected ? E.find(this.app.edits, this.app.selected) : null;
          const mode = sel && sel.kind === 'elevation' && sel.edit.what === what ? sel.edit.mode : this.app.tools.opts.elevMode;
          const value = this.pointValue(t, { what, mode }, s, row.value);
          this.app.addElevationPoint(what, ((s % t.length) + t.length) % t.length, value);
          return;
        }
        this.app.centreOnS(s);
      }
    });
    c.addEventListener('pointerleave', () => { if (!this.drag) this.app.setCursorS(null, 'profile'); });
    c.addEventListener('dblclick', () => this.reset());
    c.addEventListener('wheel', (ev) => {
      ev.preventDefault();
      const { s } = sAt(ev);
      const f = Math.exp((ev.deltaMode === 1 ? ev.deltaY * 33 : ev.deltaY) * 0.0015);
      this.window(s - (s - this.s0) * f, s + (this.s1 - s) * f);
    }, { passive: false });
  }

  /** Sets the s window, kept inside the lap and at least 20 m. */
  window(a, b) {
    const t = this.app.primary;
    if (!t) return;
    let w = Math.max(20, Math.min(t.length, b - a));
    a = Math.max(0, Math.min(t.length - w, a));
    this.s0 = a; this.s1 = a + w;
    this.full = this.s0 <= 0 && this.s1 >= t.length;
    this.requestRender();
  }

  /** Brings an s into view (keeping the zoom). */
  reveal(s) {
    if (s >= this.s0 && s <= this.s1) return;
    const w = this.s1 - this.s0;
    this.window(s - w / 2, s + w / 2);
  }
}
