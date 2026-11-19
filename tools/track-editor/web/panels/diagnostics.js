// Diagnostics tab: the importer's files for a build (overlays, report,
// profile); images open in a pan-and-zoom viewer, text shows here.

import { h, fill } from '../dom.js';

export function diagnosticsPanel(app, el) {
  let files = null, error = null, loadedFor = null, open = null, text = null, loading = false;

  async function load() {
    const key = `${app.track.id}:${app.build}`;
    if (loadedFor === key || loading) return;
    loading = true;
    loadedFor = key;
    files = null; error = null; open = null; text = null;
    try {
      const r = await app.api.diagnostics(app.track.id, app.build);
      files = (Array.isArray(r) ? r : r.files || []).map((f) => (typeof f === 'string' ? { name: f } : { name: f.name || f.file || f.path, size: f.size }));
    } catch (e) {
      error = e.missing ? 'Diagnostics are not available on this server (no /diagnostics endpoint yet).' : e.message;
    }
    loading = false;
    draw();
  }

  async function show(f) {
    const name = f.name;
    if (/\.(png|jpe?g|svg)$/i.test(name)) {
      viewer(app.api.diagnosticUrl(app.track.id, name, app.build), name);
      return;
    }
    open = name; text = 'Loading…';
    draw();
    try {
      const r = await app.api.diagnosticText(app.track.id, name, app.build);
      text = typeof r === 'string' ? r : JSON.stringify(r, null, 2);
    } catch (e) { text = e.message; }
    draw();
  }

  function draw() {
    if (!app.track) { fill(el); return; }
    const head = h('div', { class: 'toolrow' },
      h('span', { class: 'muted' }, `${app.build} build`),
      h('span', { class: 'spacer' }),
      h('button', { class: 'small', onclick: () => { loadedFor = null; load(); } }, 'Refresh'));
    if (error) { fill(el, head, h('p', { class: 'muted' }, error)); return; }
    if (!files) { fill(el, head, h('p', { class: 'muted' }, 'Loading…')); return; }
    const size = (b) => (b == null ? '' : b > 1 << 20 ? `${(b / (1 << 20)).toFixed(1)} MB` : `${Math.ceil(b / 1024)} kB`);
    fill(el, head,
      files.length ? h('div', { class: 'file-list' }, files.map((f) => h('button', { class: f.name === open ? 'on' : '', onclick: () => show(f) },
        f.name, f.size != null ? h('span', { class: 'muted' }, `  ${size(f.size)}`) : null))) : h('p', { class: 'muted' }, 'No files for this build.'),
      open ? [h('h2', { class: 'mono' }, open), h('pre', { class: 'log', style: { maxHeight: 'none' } }, text)] : null);
  }

  return {
    render() {
      if (!app.track) return draw();
      if (loadedFor !== `${app.track.id}:${app.build}`) load();
      draw();
    },
  };
}

/** A full-window image viewer: wheel zooms about the cursor, drag pans. */
export function viewer(url, title) {
  const root = document.getElementById('viewer');
  const stage = document.getElementById('viewer-stage');
  const img = document.getElementById('viewer-img');
  document.getElementById('viewer-title').textContent = title;
  let k = 1, x = 0, y = 0, drag = null;
  const apply = () => { img.style.transform = `translate(${x}px, ${y}px) scale(${k})`; };
  const fit = () => {
    const r = stage.getBoundingClientRect();
    k = Math.min(r.width / (img.naturalWidth || 1), r.height / (img.naturalHeight || 1), 4);
    x = (r.width - img.naturalWidth * k) / 2; y = (r.height - img.naturalHeight * k) / 2;
    apply();
  };
  img.onload = fit;
  img.src = url;
  root.hidden = false;
  stage.onwheel = (ev) => {
    ev.preventDefault();
    const r = stage.getBoundingClientRect();
    const px = ev.clientX - r.left, py = ev.clientY - r.top;
    const f = Math.exp(-ev.deltaY * 0.0015);
    x = px - (px - x) * f; y = py - (py - y) * f; k *= f;
    apply();
  };
  stage.onpointerdown = (ev) => { drag = [ev.clientX, ev.clientY]; stage.setPointerCapture(ev.pointerId); stage.style.cursor = 'grabbing'; };
  stage.onpointermove = (ev) => { if (!drag) return; x += ev.clientX - drag[0]; y += ev.clientY - drag[1]; drag = [ev.clientX, ev.clientY]; apply(); };
  stage.onpointerup = () => { drag = null; stage.style.cursor = ''; };
  const close = () => { root.hidden = true; img.src = ''; document.removeEventListener('keydown', onKey, true); };
  const onKey = (ev) => { if (ev.key === 'Escape') { ev.stopPropagation(); close(); } };
  document.addEventListener('keydown', onKey, true);
  document.getElementById('viewer-close').onclick = close;
  document.getElementById('viewer-fit').onclick = fit;
}
