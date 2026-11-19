// Profiles along the lap under the map: elevation, width, bank, curvature
// (and the preview's width minus the current's when there is a preview),
// with kerb and run-off bands, a shared s cursor and its own s zoom.
// Each pixel column draws the min-max of its stations, so the whole lap is
// a few thousand line segments.

import { stationAtS, widthDifference, radiusText } from './geometry.js';
import { C, num, signed } from './dom.js';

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
    const key = `${t.build}:${t.n}:${cur ? cur.n : 0}:${prev ? prev.n : 0}`;
    if (this.cache && this.cache.key === key && this.cache.t === t && this.cache.findings === this.app.findingsBand) return this.cache;
    const width = new Float64Array(t.n), curv = new Float64Array(t.n);
    for (let i = 0; i < t.n; i++) { width[i] = 2 * t.half_width[i]; curv[i] = t.curvature[i] * 1000; }
    const rows = [
      { key: 'z', label: 'Elevation', unit: 'm', data: t.z, d: 2 },
      { key: 'width', label: 'Width', unit: 'm', data: width, d: 2 },
      { key: 'bank', label: 'Bank', unit: '°', data: t.bank_deg, d: 2 },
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

    rows.forEach((row, k) => {
      const top = 2 + k * L.rowH, bottom = top + L.rowH - 4;
      let lo = Infinity, hi = -Infinity;
      for (let i = i0; i <= i1; i++) { const v = row.data[i]; if (v < lo) lo = v; if (v > hi) hi = v; }
      if (row.zero) { const m = Math.max(Math.abs(lo), Math.abs(hi), 1e-3); lo = -m; hi = m; }
      if (!(hi > lo)) { hi = lo + 1; lo -= 0; }
      const pad = (hi - lo) * 0.08;
      lo -= pad; hi += pad;
      const Y = (v) => bottom - ((v - lo) / (hi - lo)) * (bottom - top);
      // Frame and zero line.
      ctx.strokeStyle = line;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(GUTTER_L, Math.round(bottom + 2) + 0.5); ctx.lineTo(plotR, Math.round(bottom + 2) + 0.5);
      if (row.zero) { const y0 = Math.round(Y(0)) + 0.5; ctx.moveTo(GUTTER_L, y0); ctx.lineTo(plotR, y0); }
      ctx.stroke();
      // The series: min-max per pixel column.
      ctx.save();
      ctx.beginPath();
      ctx.rect(GUTTER_L, top - 1, plotR - GUTTER_L, bottom - top + 2);
      ctx.clip();
      ctx.beginPath();
      const span = i1 - i0;
      const cols = plotR - GUTTER_L;
      if (span <= cols * 1.5) {
        for (let i = i0; i <= i1; i++) {
          const x = this.sToX(t.s[i]), y = Y(row.data[i]);
          if (i === i0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
        }
      } else {
        let i = i0;
        for (let c = 0; c <= cols; c++) {
          const sEnd = this.xToS(GUTTER_L + c + 1);
          let mn = Infinity, mx = -Infinity;
          while (i <= i1 && t.s[i] < sEnd) { const v = row.data[i]; if (v < mn) mn = v; if (v > mx) mx = v; i++; }
          if (mn === Infinity) continue;
          const x = GUTTER_L + c + 0.5;
          if (c === 0) ctx.moveTo(x, Y(mn)); else ctx.lineTo(x, Y(mn));
          if (mx !== mn) ctx.lineTo(x, Y(mx));
        }
      }
      ctx.strokeStyle = row.diverging ? C.diffPos : fg;
      ctx.lineWidth = 1.2;
      ctx.stroke();
      ctx.restore();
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
      this.readout.textContent = `s ${num(t.s[ci], 1)} m · ${radiusText(t.curvature[ci])}`;
    } else this.readout.textContent = '';
  }

  bind() {
    const c = this.canvas;
    const sAt = (ev) => {
      const r = c.getBoundingClientRect();
      return { x: ev.clientX - r.left, s: this.xToS(ev.clientX - r.left) };
    };
    c.addEventListener('pointerdown', (ev) => {
      const { x } = sAt(ev);
      this.drag = { x, moved: 0, id: ev.pointerId };
      c.setPointerCapture(ev.pointerId);
    });
    c.addEventListener('pointermove', (ev) => {
      const { x, s } = sAt(ev);
      const t = this.app.primary;
      if (!t) return;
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
      if (d && d.moved <= 3) {
        const { x, s } = sAt(ev);
        if (x >= GUTTER_L && x <= this.w - GUTTER_R) this.app.centreOnS(s);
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
