// The map: a 2D canvas in the track frame (x east, y up), device-pixel
// exact. Drag pans, the wheel zooms about the cursor; it draws only when
// something asked for a frame. Tools get the pointer first (see tools.js).

const MIN_SCALE = 0.02; // CSS px a metre
const MAX_SCALE = 64;

export class MapView {
  /**
   * `hooks`: draw(ctx, map) for the frame; pointer(kind, ev, world) from
   * the tools, returning true when it took the event; hover(world|null);
   * viewChanged().
   */
  constructor(canvas, hooks) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d', { alpha: false });
    this.hooks = hooks;
    this.cx = 0; this.cy = 0; this.scale = 0.5;
    this.w = 1; this.h = 1; this.dpr = window.devicePixelRatio || 1;
    this.frameTimes = [];
    this.pending = false;
    this.drag = null;
    this.mouse = null; // last pointer position in CSS px
    new ResizeObserver(() => this.resize()).observe(canvas);
    this.resize();
    this.bindInput();
  }

  resize() {
    const r = this.canvas.getBoundingClientRect();
    this.dpr = window.devicePixelRatio || 1;
    this.w = Math.max(1, r.width);
    this.h = Math.max(1, r.height);
    const W = Math.round(this.w * this.dpr), H = Math.round(this.h * this.dpr);
    if (this.canvas.width !== W || this.canvas.height !== H) {
      this.canvas.width = W;
      this.canvas.height = H;
    }
    this.requestRender();
  }

  /** Frame point -> CSS px. */
  toScreen(x, y) {
    return [(x - this.cx) * this.scale + this.w / 2, this.h / 2 - (y - this.cy) * this.scale];
  }

  /** CSS px -> frame point. */
  toWorld(sx, sy) {
    return [(sx - this.w / 2) / this.scale + this.cx, (this.h / 2 - sy) / this.scale + this.cy];
  }

  /** The frame rectangle on screen, grown by `pad` CSS px. */
  bounds(pad = 0) {
    const [x0, y1] = this.toWorld(-pad, -pad);
    const [x1, y0] = this.toWorld(this.w + pad, this.h + pad);
    return { x0, y0, x1, y1 };
  }

  /** Draw in frame metres from here on (lineWidth in metres: use px()). */
  worldTransform(ctx = this.ctx) {
    const k = this.scale * this.dpr;
    ctx.setTransform(k, 0, 0, -k, (this.w / 2 - this.cx * this.scale) * this.dpr, (this.h / 2 + this.cy * this.scale) * this.dpr);
  }

  /** Draw in CSS px from here on. */
  screenTransform(ctx = this.ctx) {
    ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
  }

  /** CSS px in frame metres. */
  px(v) {
    return v / this.scale;
  }

  setView(cx, cy, scale) {
    this.cx = cx; this.cy = cy;
    if (scale !== undefined) this.scale = Math.min(MAX_SCALE, Math.max(MIN_SCALE, scale));
    this.requestRender();
    this.hooks.viewChanged();
  }

  /** Fit a frame rectangle [x0, y0, x1, y1]. */
  fit(b) {
    // Clear of what floats over the map: the toolbar on the left, the
    // tool's hint on top, the readout and scale bar below (CSS px).
    const inset = this.w > 700 ? { l: 140, t: 52, r: 24, b: 44 } : { l: 8, t: 8, r: 8, b: 8 };
    const w = this.w - inset.l - inset.r, hgt = this.h - inset.t - inset.b;
    const s = Math.min(w / Math.max(1, b[2] - b[0]), hgt / Math.max(1, b[3] - b[1])) * 0.96;
    // The box's centre goes to the middle of the free rectangle.
    const dx = (inset.l - inset.r) / 2 / s, dy = (inset.b - inset.t) / 2 / s;
    this.setView((b[0] + b[2]) / 2 - dx, (b[1] + b[3]) / 2 - dy, s);
  }

  /** Zoom by a factor about a CSS px point. */
  zoomAt(factor, sx, sy) {
    const [wx, wy] = this.toWorld(sx, sy);
    const s = Math.min(MAX_SCALE, Math.max(MIN_SCALE, this.scale * factor));
    // Keep the world point under the cursor.
    this.cx = wx - (sx - this.w / 2) / s;
    this.cy = wy - (this.h / 2 - sy) / s;
    this.scale = s;
    this.requestRender();
    this.hooks.viewChanged();
  }

  panBy(dx, dy) {
    this.cx -= dx / this.scale;
    this.cy += dy / this.scale;
    this.requestRender();
    this.hooks.viewChanged();
  }

  requestRender() {
    if (this.pending) return;
    this.pending = true;
    requestAnimationFrame(() => {
      this.pending = false;
      const t0 = performance.now();
      this.hooks.draw(this.ctx, this);
      const dt = performance.now() - t0;
      this.frameTimes.push(dt);
      if (this.frameTimes.length > 240) this.frameTimes.shift();
    });
  }

  eventPoint(ev) {
    const r = this.canvas.getBoundingClientRect();
    return [ev.clientX - r.left, ev.clientY - r.top];
  }

  bindInput() {
    const c = this.canvas;
    c.addEventListener('pointerdown', (ev) => {
      c.focus({ preventScroll: true });
      const [sx, sy] = this.eventPoint(ev);
      const world = this.toWorld(sx, sy);
      if (ev.button === 1 || (ev.button === 0 && ev.shiftKey && !ev.altKey)) {
        this.drag = { kind: 'pan', sx, sy, moved: 0, id: ev.pointerId };
        c.setPointerCapture(ev.pointerId);
        return;
      }
      if (ev.button !== 0) return;
      // The tools may take the press (a handle to drag).
      if (this.hooks.pointer('down', ev, world, [sx, sy])) {
        this.drag = { kind: 'tool', sx, sy, moved: 0, id: ev.pointerId };
      } else {
        this.drag = { kind: 'pan', sx, sy, moved: 0, id: ev.pointerId, click: true };
      }
      c.setPointerCapture(ev.pointerId);
    });
    c.addEventListener('pointermove', (ev) => {
      const [sx, sy] = this.eventPoint(ev);
      this.mouse = [sx, sy];
      const world = this.toWorld(sx, sy);
      if (this.drag && this.drag.id === ev.pointerId) {
        const dx = sx - this.drag.sx, dy = sy - this.drag.sy;
        this.drag.moved += Math.hypot(dx, dy);
        if (this.drag.kind === 'pan') {
          if (this.drag.moved > 3 || !this.drag.click) {
            this.panBy(dx, dy);
            c.style.cursor = 'grabbing';
          }
          this.drag.sx = sx; this.drag.sy = sy;
        } else {
          this.hooks.pointer('drag', ev, world, [sx, sy]);
        }
      }
      this.hooks.hover(world, [sx, sy], ev);
    });
    const end = (ev) => {
      if (!this.drag || this.drag.id !== ev.pointerId) return;
      const [sx, sy] = this.eventPoint(ev);
      const world = this.toWorld(sx, sy);
      const d = this.drag;
      this.drag = null;
      c.style.cursor = '';
      if (d.kind === 'tool') this.hooks.pointer('up', ev, world, [sx, sy]);
      else if (d.click && d.moved <= 3 && ev.type === 'pointerup') this.hooks.pointer('click', ev, world, [sx, sy]);
    };
    c.addEventListener('pointerup', end);
    c.addEventListener('pointercancel', end);
    c.addEventListener('pointerleave', () => {
      if (!this.drag) { this.mouse = null; this.hooks.hover(null); }
    });
    c.addEventListener('dblclick', (ev) => {
      const [sx, sy] = this.eventPoint(ev);
      this.hooks.pointer('dblclick', ev, this.toWorld(sx, sy), [sx, sy]);
    });
    c.addEventListener('contextmenu', (ev) => {
      ev.preventDefault();
      const [sx, sy] = this.eventPoint(ev);
      this.hooks.pointer('context', ev, this.toWorld(sx, sy), [sx, sy]);
    });
    c.addEventListener('wheel', (ev) => {
      ev.preventDefault();
      const [sx, sy] = this.eventPoint(ev);
      // Pixel deltas (trackpads) zoom smoothly, line deltas by steps.
      const dy = ev.deltaMode === 1 ? ev.deltaY * 33 : ev.deltaY;
      this.zoomAt(Math.exp(-dy * 0.0015), sx, sy);
    }, { passive: false });
  }

  /** Mean and 95th percentile of recent draw times [ms]. */
  drawStats() {
    const a = [...this.frameTimes].sort((x, y) => x - y);
    if (!a.length) return null;
    return { n: a.length, mean: a.reduce((p, q) => p + q, 0) / a.length, p95: a[Math.floor(a.length * 0.95)], max: a[a.length - 1] };
  }
}
