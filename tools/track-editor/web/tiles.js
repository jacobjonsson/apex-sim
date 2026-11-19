// Map tiles from the server: a cache of decoded bitmaps (LRU), a queue
// nearest the view centre first with a few loads at once, stale loads
// aborted when the view leaves them, and the coarser (or finer) level
// drawn where a tile has not come yet.

import { tileLevel, tileSize, tilesFor } from './geometry.js';

const MAX_TILES = 700;
const MAX_LOADS = 4;

export class Tiles {
  /**
   * `urlOf(layer, z, x, y)` gives a tile's URL; `onChange()` asks for a
   * redraw; `onLayerError(layer, message, missing)` reports a layer the
   * server cannot draw.
   */
  constructor(urlOf, onChange, onLayerError) {
    this.urlOf = urlOf;
    this.onChange = onChange;
    this.onLayerError = onLayerError;
    this.cache = new Map(); // url -> {state, img, ctrl, used, z}
    this.queue = [];
    this.loading = 0;
    this.tick = 0;
    this.failedLayers = new Map();
  }

  /** Forget everything (new track or build). */
  reset() {
    for (const e of this.cache.values()) {
      if (e.ctrl) e.ctrl.abort();
      if (e.img && e.img.close) e.img.close();
    }
    this.cache.clear();
    this.queue = [];
    this.loading = 0;
    this.failedLayers.clear();
  }

  /**
   * Draws one layer for a view: `view` has the frame rectangle (x0, y0,
   * x1, y1) on screen, the device pixels a metre (`dppm`) and `toScreen`
   * mapping a frame point to device pixels.
   */
  /** Starts a frame: tiles its draws do not ask for may be dropped at endFrame. */
  beginFrame() {
    this.tick++;
    this.wanted = new Set();
  }

  /** Ends a frame: drops what it did not want, starts loads. */
  endFrame(view) {
    this.prune(this.wanted || new Set(), tileLevel(view.dppm));
    this.pump();
  }

  draw(ctx, layer, opacity, view) {
    if (this.failedLayers.has(layer)) return;
    const z = tileLevel(view.dppm);
    const want = tilesFor(z, view.x0, view.y0, view.x1, view.y1);
    const cx = (view.x0 + view.x1) / 2, cy = (view.y0 + view.y1) / 2;
    const size = tileSize(z);
    const wanted = this.wanted || new Set();
    ctx.globalAlpha = opacity;
    ctx.imageSmoothingEnabled = true;
    ctx.imageSmoothingQuality = z >= 3 ? 'low' : 'medium';
    const missing = [];
    for (const t of want) {
      const url = this.urlOf(layer, z, t.x, t.y);
      wanted.add(url);
      const e = this.cache.get(url);
      if (e && e.state === 'ok') {
        e.used = this.tick;
        this.blit(ctx, e.img, z, t.x, t.y, 0, 0, 256, view);
      } else {
        if (e && e.state === 'empty') { e.used = this.tick; continue; }
        missing.push(t);
        if (!e) {
          const d = Math.hypot((t.x + 0.5) * size - cx, (t.y + 0.5) * size - cy);
          this.enqueue(url, layer, z, d);
        }
      }
    }
    // Fallbacks under the missing tiles: a loaded parent (up to 4 levels
    // coarser), else the four children one level finer.
    for (const t of missing) {
      let drawn = false;
      for (let k = 1; k <= 4 && !drawn; k++) {
        const pz = z - k;
        if (pz < -6) break;
        const px = Math.floor(t.x / 2 ** k), py = Math.floor(t.y / 2 ** k);
        const p = this.cache.get(this.urlOf(layer, pz, px, py));
        if (p && p.state === 'ok') {
          p.used = this.tick;
          const sub = 256 / 2 ** k;
          const sx = (t.x - px * 2 ** k) * sub;
          // Rows run from the north: the child's row offset from the parent's top.
          const sy = (2 ** k - 1 - (t.y - py * 2 ** k)) * sub;
          this.blit(ctx, p.img, z, t.x, t.y, sx, sy, sub, view);
          drawn = true;
        }
      }
      if (!drawn && z + 1 <= 4) {
        for (let a = 0; a < 2; a++) for (let b = 0; b < 2; b++) {
          const c = this.cache.get(this.urlOf(layer, z + 1, 2 * t.x + a, 2 * t.y + b));
          if (c && c.state === 'ok') { c.used = this.tick; this.blit(ctx, c.img, z + 1, 2 * t.x + a, 2 * t.y + b, 0, 0, 256, view); }
        }
      }
    }
    ctx.globalAlpha = 1;
  }

  /** Draws the source rect (sx, sy, side s px) of a tile image over tile (z, x, y). */
  blit(ctx, img, z, x, y, sx, sy, s, view) {
    const size = tileSize(z);
    const [ax, ay] = view.toScreen(x * size, (y + 1) * size);
    const [bx, by] = view.toScreen((x + 1) * size, y * size);
    // Round outwards to whole device pixels so neighbours meet without seams.
    const l = Math.floor(ax), t = Math.floor(ay), r = Math.ceil(bx), b = Math.ceil(by);
    ctx.drawImage(img, sx, sy, s, s, l, t, r - l, b - t);
  }

  enqueue(url, layer, z, priority) {
    const e = { state: 'queued', img: null, ctrl: null, used: this.tick, z, layer, priority, url };
    this.cache.set(url, e);
    this.queue.push(e);
  }

  /** Drops queued tiles the view no longer wants; aborts loads of other levels. */
  prune(wanted, z) {
    this.queue = this.queue.filter((e) => {
      if (wanted.has(e.url)) return true;
      if (e.used === this.tick) return true;
      this.cache.delete(e.url);
      return false;
    });
    for (const e of this.cache.values()) {
      if (e.state === 'loading' && e.z !== z && !wanted.has(e.url) && this.tick - e.used > 2) {
        e.ctrl.abort();
      }
    }
    if (this.cache.size > MAX_TILES) {
      const done = [...this.cache.values()].filter((e) => e.state === 'ok' || e.state === 'empty' || e.state === 'error');
      done.sort((a, b) => a.used - b.used);
      for (const e of done.slice(0, this.cache.size - MAX_TILES)) {
        if (e.img && e.img.close) e.img.close();
        this.cache.delete(e.url);
      }
    }
  }

  pump() {
    if (this.loading >= MAX_LOADS || !this.queue.length) return;
    this.queue.sort((a, b) => a.priority - b.priority);
    while (this.loading < MAX_LOADS && this.queue.length) this.load(this.queue.shift());
  }

  async load(e) {
    e.state = 'loading';
    e.ctrl = new AbortController();
    this.loading++;
    try {
      const res = await fetch(e.url, { signal: e.ctrl.signal });
      if (res.status === 204) {
        // No data there (outside the raster): nothing to draw, nothing to ask again.
        e.state = 'empty';
      } else if (!res.ok) {
        const body = await res.json().catch(() => ({}));
        const msg = body.error || `${res.status}`;
        e.state = 'error';
        // A layer the server does not have (or cannot draw for this track).
        if (res.status === 400 || res.status === 404) {
          if (!this.failedLayers.has(e.layer)) {
            this.failedLayers.set(e.layer, msg);
            this.onLayerError(e.layer, msg, res.status === 404 || /no layer/i.test(msg));
          }
        }
      } else {
        const blob = await res.blob();
        e.img = await createImageBitmap(blob);
        e.state = 'ok';
      }
    } catch (err) {
      // Aborted: forget it so it is asked again when wanted.
      if (err.name === 'AbortError') this.cache.delete(e.url);
      else e.state = 'error';
    } finally {
      e.ctrl = null;
      this.loading--;
      this.onChange();
      this.pump();
    }
  }

  /** Whether any tile is on its way (for the status line). */
  busy() {
    return this.loading + this.queue.length;
  }
}
