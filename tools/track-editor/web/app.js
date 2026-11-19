// The track editor's browser app (APE-412, APE-414, APE-415): wires the
// server's API to the map, the profiles and the panels, and keeps the
// state they share (track, build, edits and their history, notes, the s
// cursor, jobs). Everything that can be pure lives in geometry.js,
// edits.js and hash.js.

import { api, connectEvents } from './api.js';
import { h, fill, store, modal, num, signed } from './dom.js';
import { prepareTrack, locate, stationAtS, sOfGrid, frameToGrid, gridToFrame, deltaS } from './geometry.js';
import * as E from './edits.js';
import * as Ev from './elevation.js';
import { parseHash, formatHash } from './hash.js';
import { MapView } from './map.js';
import { Tiles } from './tiles.js';
import { OVERLAYS, drawTrack, drawScenery, drawLines, drawLabels, drawCursor, drawNotes, noteAt } from './overlays.js';
import { Tools } from './tools.js';
import { Profiles } from './profiles.js';
import { inspectPanel } from './panels/inspect.js';
import { editsPanel } from './panels/edits.js';
import { notesPanel } from './panels/notes.js';
import { buildPanel } from './panels/build.js';
import { diagnosticsPanel } from './panels/diagnostics.js';
import { findingsPanel, drawFindings, findingAt } from './panels/findings.js';
import { Section } from './section.js';
import { View3D } from './view3d.js';

const TILE_LAYERS = [
  { key: 'photo', label: 'Aerial photo', on: true, op: 1 },
  { key: 'hillshade', label: 'Hillshade', on: false, op: 0.6 },
  { key: 'height', label: 'Height (DSM − DTM)', on: false, op: 0.7 },
  { key: 'asphalt', label: 'Asphalt', on: false, op: 0.6 },
  { key: 'slope', label: 'Slope', on: false, op: 0.6 },
  { key: 'heightmap', label: 'Heightmap', on: false, op: 0.7 },
];

const $ = (id) => document.getElementById(id);

const app = {
  api,
  store,
  tracks: [],
  track: null,
  build: 'current',
  geo: { current: null, preview: null },
  get primary() { return this.geo[this.build] || this.geo.current || this.geo.preview; },

  edits: E.normalize({}),
  editsMeta: null,
  editsAvailable: false,
  editsError: null,
  saved: E.fingerprint({}),
  dirty: false,
  history: new E.History(),
  selected: null,

  notes: [],
  notesAvailable: false,
  notesError: null,
  selectedNote: null,

  show: Object.fromEntries(OVERLAYS.map((o) => [o.key, o.on])),
  layers: Object.fromEntries(TILE_LAYERS.map((l) => [l.key, { on: l.on, op: l.op }])),
  layerState: {}, // key -> message when the server cannot draw it
  stamp: { current: 0, preview: 0 },

  cursor: null, // {s, i, src, offset?, x?, y?}
  pinned: null,

  author: store.get('author', 'jacob'),
  events: 'connecting',
  activeJob: null,
  lastBuild: null,
  lastLap: null,
  buildsAvailable: true,
  lapsAvailable: true,
  buildsError: null,

  listeners: {},
  on(type, fn) { (this.listeners[type] ||= []).push(fn); },
  emit(type, data) { for (const fn of this.listeners[type] || []) fn(data); },

  requestRender() { this.map.requestRender(); },
};
window.trackEditor = app; // for the console and browser checks

// ---------------------------------------------------------------- views

const map = new MapView($('map'), {
  draw: (ctx, m) => drawMap(ctx, m),
  pointer: (kind, ev, world, screen) => app.tools.pointer(kind, ev, world, screen),
  hover: (world, screen, ev) => onHover(world, screen, ev),
  viewChanged: () => { scheduleHash(); updateScaleBar(); },
});
app.map = map;

const tiles = new Tiles(
  (layer, z, x, y) => api.tileUrl(app.track.id, layer, z, x, y, app.build, app.stamp[app.build]),
  () => map.requestRender(),
  (layer, msg, missing) => {
    app.layerState[layer] = msg || (missing ? 'no data for this track' : 'cannot be drawn');
    renderLayersMenu();
  },
);

app.tiles = tiles;
app.tools = new Tools(app);
app.profiles = new Profiles($('profile-canvas'), app);
const panels = {
  inspect: inspectPanel(app, $('tab-inspect')),
  edits: editsPanel(app, $('tab-edits')),
  notes: notesPanel(app, $('tab-notes')),
  build: buildPanel(app, $('tab-build')),
  diagnostics: diagnosticsPanel(app, $('tab-diagnostics')),
  findings: findingsPanel(app, $('tab-findings')),
};
app.section = new Section(app);
app.view3d = new View3D(app);
let activeTab = store.get('tab', 'inspect');

function renderPanel(name) {
  if (name === activeTab) panels[name].render();
}

function drawMap(ctx, m) {
  const t = app.primary;
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.fillStyle = mapBg;
  ctx.fillRect(0, 0, m.canvas.width, m.canvas.height);
  if (!t) return;
  // Tiles in device pixels.
  const b = m.bounds(0);
  const dpr = m.dpr;
  const view = { x0: b.x0, y0: b.y0, x1: b.x1, y1: b.y1, dppm: m.scale * dpr, toScreen: (x, y) => { const p = m.toScreen(x, y); return [p[0] * dpr, p[1] * dpr]; } };
  tiles.beginFrame();
  for (const l of TILE_LAYERS) {
    const st = app.layers[l.key];
    if (st.on && st.op > 0) tiles.draw(ctx, l.key, st.op, view);
  }
  tiles.endFrame(view);

  // The track in the frame.
  m.worldTransform(ctx);
  const show = app.show;
  const other = app.build === 'current' ? app.geo.preview : app.geo.current;
  const comparing = show.compare && show.edges && app.geo.preview && app.geo.current && other;
  drawTrack(ctx, m, t, comparing && app.build === 'current' ? { ...show, edges: false } : show);
  drawScenery(ctx, m, t, show);
  drawLines(ctx, m, t, show);
  if (comparing) {
    const dx = other.origin[0] - t.origin[0], dy = other.origin[1] - t.origin[1];
    if (app.build === 'current') {
      drawTrack(ctx, m, t, { edges: true }, { edgeStyle: 'dim', edgesOnly: true });
      ctx.save(); ctx.translate(dx, dy);
      drawTrack(ctx, m, other, { edges: true }, { edgesOnly: true });
      ctx.restore();
    } else {
      ctx.save(); ctx.translate(dx, dy);
      drawTrack(ctx, m, other, { edges: true }, { edgeStyle: 'dim', edgesOnly: true });
      ctx.restore();
    }
  }
  // Screen space: labels, edits, notes, the cursor.
  m.screenTransform(ctx);
  drawLabels(ctx, m, t, show);
  app.tools.draw(ctx);
  if (show.findings) drawFindings(ctx, m, app.findings, t.origin, app.selectedFinding);
  app.section.drawOnMap(ctx, m);
  if (show.notes && app.notesAvailable) drawNotes(ctx, m, app.notes, t.origin, app.selectedNote);
  if (app.pinned != null) drawCursor(ctx, m, t, app.pinned, '#ffd27a');
  if (app.cursor && app.cursor.i != null) drawCursor(ctx, m, t, app.cursor.i);
}

function onHover(world, screen) {
  const t = app.primary;
  if (!world || !t) {
    $('readout').textContent = '';
    if (app.cursor && app.cursor.src === 'map') setCursor(null);
    $('tool-hint').hidden = true;
    return;
  }
  const l = locate(t, world[0], world[1]);
  const [E_, N] = frameToGrid(t.origin, world[0], world[1]);
  const near = l && Math.abs(l.offset) < t.half_width[l.i] + 60;
  const parts = [];
  if (l && near) parts.push(`s ${num(l.s, 1).padStart(6)} m   off ${signed(l.offset, 2).padStart(7)} m`);
  parts.push(`x ${num(world[0], 2)}  y ${num(world[1], 2)}`);
  if (t.hasFrame) parts.push(`E ${num(E_, 2)}  N ${num(N, 2)}`);
  $('readout').textContent = parts.join('   ');
  setCursor(l && near ? { s: l.s, i: l.i, offset: l.offset, x: world[0], y: world[1], src: 'map' } : null);
  app.tools.hover(world, screen);
}

function setCursor(c) {
  const prev = app.cursor;
  if (!c && !prev) return;
  app.cursor = c;
  map.requestRender();
  app.profiles.requestRender();
  app.emit('cursor');
  if (activeTab === 'inspect' && app.pinned == null) panels.inspect.render();
}

app.setCursorS = (s, src) => {
  const t = app.primary;
  if (s == null || !t) { if (app.cursor && app.cursor.src === src) setCursor(null); return; }
  setCursor({ s, i: stationAtS(t, s), src });
};

app.setCursorStation = (i, src) => {
  const t = app.primary;
  setCursor(i == null || !t ? null : { s: t.s[i], i, src });
};

app.pinStation = (i) => {
  app.pinned = i;
  app.emit('cursor');
  map.requestRender();
  if (i != null && activeTab !== 'inspect') showTab('inspect');
  panels.inspect.render();
};

app.centreOnS = (s) => {
  const t = app.primary;
  if (!t) return;
  const i = stationAtS(t, s);
  map.setView(t.x[i], t.y[i], map.scale < 0.8 ? 2 : map.scale);
  app.setCursorS(s, 'goto');
  app.profiles.reveal(s);
};

app.noteAt = (screen) => noteAt(map, app.notes, app.primary.origin, screen[0], screen[1]);
app.findingAt = (screen) => (app.show.findings ? findingAt(map, app.findings, app.primary.origin, screen[0], screen[1]) : null);
app.findings = [];
app.selectedFinding = null;
app.selectFinding = (id) => {
  app.selectedFinding = id;
  if (id && activeTab !== 'findings') showTab('findings');
  else renderPanel('findings');
  map.requestRender();
  app.profiles.requestRender();
};

app.sOfGrid = (p) => sOfGrid(app.geo.current || app.primary, p);

// ------------------------------------------------- elevation edits (APE-424)

let elevationCache = null;
/**
 * The current build's height (frame [m]) and bank [deg] per station with
 * the elevation edits as they stand here applied (before any build): {z,
 * bank, results}, or null without elevation edits or a current build.
 */
app.elevation = () => {
  const t = app.geo.current;
  const list = app.edits.elevation || [];
  if (!t || !list.length) return null;
  const key = JSON.stringify(list);
  if (elevationCache && elevationCache.t === t && elevationCache.key === key) return elevationCache.value;
  const value = Ev.edited(t, list);
  elevationCache = { t, key, value };
  return value;
};

/**
 * The profile's value at s as shown on a build `t`: height in the
 * terrain's datum [m] or bank [deg]; with the edits applied on the current
 * build (`edited`), else as built.
 */
app.profileAt = (t, what, s, edited = true) => {
  const live = edited && t === app.geo.current ? app.elevation() : null;
  if (what === 'bank') return Ev.valueAt(t, live ? live.bank : t.bank_deg, s);
  return Ev.valueAt(t, live ? live.z : t.z, s) + (t.origin[2] || 0);
};

/**
 * A point at s on the shown build: into the selected elevation edit if it
 * is of this kind, else a new one (the tool's mode and blend). `value`: the
 * height (terrain datum) or bank, or the shift; null keeps the profile as
 * it is there. Returns the edit's id.
 */
app.addElevationPoint = (what, s, value) => {
  const t = app.primary;
  if (!t) return null;
  const f = app.selected ? E.find(app.edits, app.selected) : null;
  const into = f && f.kind === 'elevation' && f.edit.what === what ? f.edit : null;
  const mode = into ? into.mode : app.tools.opts.elevMode;
  const here = app.profileAt(t, what, s);
  const v = Ev.roundValue(what, value != null ? value : mode === 'shift' ? here - app.profileAt(t, what, s, false) : here);
  const p = [...Ev.gridAtS(t, s), v];
  let id = into ? into.id : null;
  if (into) {
    const k = Ev.insertIndex(t, into, s);
    app.change(`add a point to ${id}`, (e) => { E.find(e, id).edit.points.splice(k, 0, p); });
  } else {
    const blend = parseFloat(app.tools.opts.elevBlend);
    const fields = { what, mode, blend: Number.isFinite(blend) ? Math.min(Ev.BLEND_RANGE[1], Math.max(Ev.BLEND_RANGE[0], blend)) : Ev.DEFAULT_BLEND, points: [p] };
    app.change(`new ${what} ${mode}`, (e) => { id = E.add(e, 'elevation', fields).id; });
  }
  app.select(id);
  return id;
};

/**
 * An elevation edit's mode or kind changed: its values said again in the
 * new terms where they can be (set <-> shift against the current build's
 * measured profile), else the profile as it is at each point.
 */
app.setElevationKind = (id, key, to) => {
  const t = app.geo.current || app.primary;
  app.change(`${id}: ${key}`, (e) => {
    const x = E.find(e, id).edit;
    if (x[key] === to) return;
    x[key] = to;
    for (const p of x.points) {
      const s = sOfGrid(t, p);
      if (s == null) continue;
      const measured = app.profileAt(t, x.what, s, false);
      if (key === 'mode') p[2] = Ev.roundValue(x.what, to === 'shift' ? p[2] - measured : p[2] + measured);
      else p[2] = Ev.roundValue(x.what, x.mode === 'shift' ? 0 : measured);
    }
  });
};

function updateScaleBar() {
  const target = 110 / map.scale; // metres in ~110 px
  const steps = [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000];
  const m = steps.reduce((a, b) => (b <= target ? b : a), 1);
  $('scalebar-bar').style.width = `${m * map.scale}px`;
  $('scalebar-text').textContent = `${m >= 1000 ? `${m / 1000} km` : `${m} m`} · ${num(1 / map.scale, 2)} m/px`;
}

// ---------------------------------------------------------------- hash

let hashTimer = null;
let applyingHash = false;
function scheduleHash() {
  if (applyingHash) return;
  clearTimeout(hashTimer);
  hashTimer = setTimeout(writeHash, 250);
}

function writeHash() {
  const t = app.primary;
  if (!app.track || !t) return;
  const at = frameToGrid(t.origin, map.cx, map.cy);
  const tilesOn = Object.fromEntries(Object.entries(app.layers).filter(([, v]) => v.on).map(([k, v]) => [k, v.op]));
  const hash = formatHash({ track: app.track.id, build: app.build, at, zoom: Math.log2(map.scale), tiles: tilesOn, show: Object.keys(app.show).filter((k) => app.show[k]) });
  if (hash !== location.hash) history.replaceState(null, '', hash);
}

function applyHashView(p) {
  const t = app.primary;
  if (!t) return false;
  if (p.tiles) for (const l of TILE_LAYERS) app.layers[l.key] = { on: l.key in p.tiles, op: p.tiles[l.key] ?? app.layers[l.key].op };
  if (p.show) for (const o of OVERLAYS) app.show[o.key] = p.show.includes(o.key);
  if (p.at) {
    const [x, y] = gridToFrame(t.origin, p.at);
    applyingHash = true;
    map.setView(x, y, p.zoom != null ? 2 ** p.zoom : map.scale);
    applyingHash = false;
    return true;
  }
  return false;
}

// ---------------------------------------------------------------- loading

function message(text) {
  const el = $('map-msg');
  el.textContent = text || '';
  el.hidden = !text;
}

app.error = (title, e) => {
  modal(title, h('p', { class: 'mono' }, e && e.message ? e.message : String(e)), [{ label: 'Close', value: null }]);
};

async function init() {
  applyTheme(store.get('theme', 'dark'));
  restoreSizes();
  bindChrome();
  renderLayersMenu();
  showTab(activeTab);
  try {
    app.tracks = await api.tracks();
  } catch (e) {
    message(`Cannot list the tracks: ${e.message}`);
    return;
  }
  fill($('track-picker'), app.tracks.map((t) => h('option', { value: t.id, disabled: !t.built }, `${t.name}${t.built ? '' : ' (not built)'}`)));
  const p = parseHash(location.hash);
  const want = app.tracks.find((t) => t.id === p.track && t.built) || app.tracks.find((t) => t.built);
  if (!want) { message('No built track. Build it first (track-editor build ID --apply, or the wizard).'); return; }
  if (p.build) app.build = p.build;
  await loadTrack(want.id, p);
  connectEvents(onEvent, (state) => {
    app.events = state;
    updateJobStatus();
    if (state === 'missing') startFallbackPolling();
  });
  window.addEventListener('hashchange', async () => {
    const q = parseHash(location.hash);
    if (q.track && app.track && q.track !== app.track.id) await loadTrack(q.track, q);
    else {
      if (q.build && q.build !== app.build) setBuild(q.build);
      applyHashView(q);
      renderLayersMenu();
      map.requestRender();
    }
  });
}

async function loadTrack(id, hashView) {
  if (app.dirty && app.track && app.track.id !== id) {
    const ok = await modal('Unsaved edits', h('p', null, `The edits to ${app.track.name} are not saved. Switch track and lose them?`), [
      { label: 'Stay', value: false }, { label: 'Discard and switch', value: true, class: 'danger' }]);
    if (!ok) { $('track-picker').value = app.track.id; return; }
  }
  app.track = app.tracks.find((t) => t.id === id);
  $('track-picker').value = id;
  app.geo = { current: null, preview: null };
  // The last track's edits and notes are on another grid: gone before the first draw.
  app.edits = E.normalize({}); app.editsMeta = null; app.notes = [];
  app.selected = null; app.selectedNote = null; app.pinned = null; app.cursor = null;
  app.findings = []; app.findingsBand = null; app.selectedFinding = null;
  app.lastBuild = null; app.lastLap = null; app.activeJob = null;
  app.layerState = {};
  tiles.reset();
  message(`Loading ${app.track.name}…`);
  // Which tile layers have data, asked alongside the geometry and applied
  // before the first draw (no tile is asked of a layer without data).
  const layers = api.layers(id).catch((e) => e);
  try {
    app.geo.current = prepareTrack(await api.geometry(id, 'current'));
  } catch (e) {
    message(`${app.track.name}: ${e.message}`);
    return;
  }
  await loadPreview();
  if (app.build === 'preview' && !app.geo.preview) app.build = 'current';
  message(null);
  updateBuildToggle();
  const t = app.primary;
  if (!(hashView && applyHashView(hashView))) map.fit(t.bbox);
  applyLayers(await layers);
  app.profiles.invalidate();
  updateScaleBar();
  await Promise.all([loadEdits(), app.loadNotes(), loadLastJobs()]);
  app.emit('geometry');
  renderAll();
  writeHash();
}

/**
 * Which tile layers the track has data for (`/api/track/{id}/layers`, or
 * the error asking for it): the rest greyed out in the layers menu; a
 * track without raw data starts on its own heightmap.
 */
function applyLayers(list) {
  if (list instanceof Error) list = null;
  const have = new Map((list || []).map((l) => [l.name, l.available]));
  for (const l of TILE_LAYERS) {
    if (list && !have.has(l.key)) app.layerState[l.key] = 'not available on this server';
    else if (list && !have.get(l.key)) app.layerState[l.key] = 'no data for this track';
  }
  app.noRaw = !app.track.has_raw || (!!list && !have.get('photo') && !have.get('hillshade'));
  if (app.noRaw) {
    // First run without raw data: the build's own heightmap is all there is.
    for (const l of TILE_LAYERS) if (app.layerState[l.key]) app.layers[l.key].on = false;
    if (have.get('heightmap') !== false) app.layers.heightmap = { on: true, op: 1 };
    banner(`${app.track.name} has no raw data here (${app.track.raw || 'no recipe'}): the map shows the built track's own heightmap. The aerial photo, the LiDAR layers and the corner names need the raw inputs (track-editor fetch ${app.track.id}).`, [], 0, null, 'raw');
  } else {
    clearBanner('raw');
    if (!TILE_LAYERS.some((l) => app.layers[l.key].on && !app.layerState[l.key])) app.layers.photo.on = true;
  }
  renderLayersMenu();
  map.requestRender();
}

/**
 * The Build tab after a reload: a job still running (followed again), the
 * last build's and laps' results from this server's jobs, else the last
 * preview summary on disk.
 */
async function loadLastJobs() {
  const id = app.track.id;
  let list = [];
  try { list = await api.jobs(id); } catch { /* an older server: no jobs list */ }
  if (!app.track || app.track.id !== id) return;
  const full = async (j) => { try { return await api.job(j.id); } catch { return null; } };
  const purpose = (j) => (j.kind === 'lap' ? 'laps' : j.target === 'apply' ? 'apply' : 'preview');
  const running = list.find((j) => j.status === 'running');
  if (running) {
    const j = await full(running);
    if (j) { app.activeJob = { ...j, purpose: purpose(j), t0: Date.parse(j.started) || Date.now() }; updateJobStatus(); pollJob(); }
  }
  const build = list.find((j) => j.kind === 'build' && j.status !== 'running');
  const lap = list.find((j) => j.kind === 'lap' && j.status !== 'running');
  if (build) {
    const j = await full(build);
    if (j) app.lastBuild = { ...(j.result || {}), target: j.target, jobError: j.status === 'failed' ? j.error : null };
  } else {
    try { app.lastBuild = { ...(await api.summary(id, 'preview')).summary, target: 'preview' }; } catch { /* none yet */ }
  }
  if (lap) {
    const j = await full(lap);
    if (j) app.lastLap = { ...(j.result || {}), ok: j.status === 'ok', error: j.error, build: j.target };
  }
  renderPanel('build');
}

async function loadPreview() {
  try {
    app.geo.preview = prepareTrack(await api.geometry(app.track.id, 'preview'));
  } catch {
    app.geo.preview = null;
  }
}

/** Reloads one build's geometry (after a build), keeping the view on the same ground. */
async function reloadGeometry(build) {
  const before = app.primary;
  const centre = before ? frameToGrid(before.origin, map.cx, map.cy) : null;
  try {
    const g = prepareTrack(await api.geometry(app.track.id, build));
    app.geo[build] = g;
  } catch (e) {
    if (build === 'preview') app.geo.preview = null;
    else { app.error('Cannot reload the track', e); return; }
  }
  app.stamp[build]++;
  app.emit('geometry');
  if (app.build === build) tiles.reset();
  if (app.build === 'preview' && !app.geo.preview) app.build = 'current';
  const t = app.primary;
  if (centre && t) { const [x, y] = gridToFrame(t.origin, centre); map.setView(x, y); }
  updateBuildToggle();
  app.profiles.invalidate();
  renderAll();
}

function setBuild(b) {
  if (b === app.build || !app.geo[b]) return;
  const before = app.primary;
  const centre = frameToGrid(before.origin, map.cx, map.cy);
  app.build = b;
  const t = app.primary;
  const [x, y] = gridToFrame(t.origin, centre);
  map.setView(x, y);
  app.pinned = null; app.cursor = null;
  updateBuildToggle();
  app.profiles.invalidate();
  app.emit('geometry');
  renderAll();
}
app.setBuild = setBuild;

function updateBuildToggle() {
  for (const b of $('build-toggle').querySelectorAll('button')) {
    b.classList.toggle('on', b.dataset.build === app.build);
    if (b.dataset.build === 'preview') {
      b.disabled = !app.geo.preview;
      b.title = app.geo.preview ? `Preview build: ${num(app.geo.preview.length, 1)} m` : 'No preview build yet';
    }
  }
}

// ---------------------------------------------------------------- edits

async function loadEdits(keepSelection) {
  try {
    const r = await api.edits(app.track.id);
    applyEditsFile(r, keepSelection);
    app.editsAvailable = true;
    app.editsError = null;
  } catch (e) {
    app.editsAvailable = false;
    app.edits = E.normalize({});
    app.editsMeta = null;
    app.editsError = e.missing ? null : `Cannot read the edits: ${e.message}`;
  }
  app.history.clear();
  app.tools.renderToolbar();
  updateSaveState();
}

function applyEditsFile(r, keepSelection) {
  app.edits = E.normalize(r.edits || {});
  app.editsMeta = { path: r.path, mtime: r.mtime, text: r.text };
  app.saved = E.fingerprint(app.edits);
  app.dirty = false;
  if (!keepSelection || !E.find(app.edits, app.selected)) app.selected = null;
}

function updateSaveState() {
  app.dirty = app.editsAvailable && E.fingerprint(app.edits) !== app.saved;
  const el = $('save-state');
  el.textContent = !app.editsAvailable ? '' : app.dirty ? 'unsaved' : 'saved';
  el.classList.toggle('dirty', app.dirty);
  $('btn-save').disabled = !app.dirty;
  $('edits-count').textContent = app.editsAvailable ? `${E.list(app.edits).length}` : '';
}

/** A change to the edits: history first, then fn(edits). */
app.change = (label, fn) => {
  app.history.record(app.edits);
  fn(app.edits);
  afterChange(true);
};
app.beginChange = () => app.history.record(app.edits);
app.changed = (final) => afterChange(final);

function afterChange(final) {
  updateSaveState();
  map.requestRender();
  if (final) {
    renderPanel('edits');
    app.profiles.requestRender();
  }
}

app.undo = () => {
  const prev = app.history.undo(app.edits);
  if (!prev) return;
  app.edits = E.normalize(prev);
  if (app.selected && !E.find(app.edits, app.selected)) app.selected = null;
  afterChange(true);
};

app.redo = () => {
  const next = app.history.redo(app.edits);
  if (!next) return;
  app.edits = E.normalize(next);
  afterChange(true);
};

app.revert = async () => {
  const ok = await modal('Revert', h('p', null, 'Drop the unsaved changes and read the edits file again?'), [{ label: 'Cancel', value: false }, { label: 'Revert', value: true, class: 'danger' }]);
  if (!ok) return;
  await loadEdits(true);
  afterChange(true);
};

app.save = async () => {
  if (!app.editsAvailable || !app.track) return false;
  if (!app.dirty) return true;
  const probs = E.problems(app.edits);
  if (probs.length) {
    await modal('Cannot save yet', h('div', null, h('p', null, 'The server would refuse these edits:'), probs.map((p) => h('p', { class: 'mono' }, p))), [{ label: 'Close', value: null }]);
    return false;
  }
  try {
    const r = await api.saveEdits(app.track.id, E.toWire(app.edits), app.editsMeta ? app.editsMeta.mtime : null);
    // Keep the history: the saved state is now the reference for "unsaved".
    app.editsMeta = { path: r.path, mtime: r.mtime, text: r.text };
    app.saved = E.fingerprint(r.edits || app.edits);
    clearBanner('edits');
    updateSaveState();
    renderPanel('edits');
    return true;
  } catch (e) {
    // 409: {error, current: the file's state now, current_mtime}.
    if (e.status === 409) return conflict(e.body && e.body.current ? { ...e.body.current, mtime: e.body.current_mtime ?? e.body.current.mtime } : null);
    app.error('Save failed', e);
    return false;
  }
};

/** The file changed on disk since it was read: theirs, or overwrite with ours. */
async function conflict(theirs) {
  const choice = await modal('The edits file changed on disk', h('div', null,
    h('p', null, 'Someone (an agent, or another tab) saved the edits file after it was read here.'),
    h('p', null, 'Load theirs drops your unsaved changes; Overwrite saves yours over theirs.')),
  [{ label: 'Cancel', value: null }, { label: 'Load theirs', value: 'theirs' }, { label: 'Overwrite', value: 'mine', class: 'danger' }]);
  if (choice === 'theirs' && theirs) {
    app.history.record(app.edits);
    applyEditsFile(theirs, true);
    afterChange(true);
    return false;
  }
  if (choice === 'mine' && theirs) {
    app.editsMeta = { ...(app.editsMeta || {}), mtime: theirs.mtime };
    return app.save();
  }
  return false;
}

/** An `edits` event: reload if nothing is unsaved here, else ask. */
async function editsChangedOutside() {
  let r;
  try { r = await api.edits(app.track.id); } catch { return; }
  if (app.editsMeta && r.mtime === app.editsMeta.mtime) return;
  if (!app.dirty) {
    applyEditsFile(r, true);
    app.history.clear();
    afterChange(true);
    banner('The edits file changed on disk and was reloaded.', [], 4000);
    return;
  }
  banner('The edits file changed on disk; you have unsaved changes here.', [
    { label: 'Reload theirs', run: () => { app.history.record(app.edits); applyEditsFile(r, true); afterChange(true); } },
    { label: 'Keep mine', run: () => { app.editsMeta = { ...(app.editsMeta || {}), mtime: r.mtime }; } },
  ], 0, null, 'edits');
}

let bannerToken = 0;
let bannerTag = null;
/**
 * A line over the map: `kind` 'error' for a failure; actions as buttons,
 * else an OK; `tag` names it for clearBanner.
 */
function banner(text, actions, timeout, kind, tag = null) {
  const el = $('banner');
  const token = ++bannerToken;
  bannerTag = tag;
  fill(el, h('span', null, text), actions.map((a) => h('button', { class: 'small', onclick: () => { el.hidden = true; a.run(); } }, a.label)),
    actions.length ? null : h('button', { class: 'small', onclick: () => { el.hidden = true; } }, 'OK'));
  el.classList.toggle('error', kind === 'error');
  el.hidden = false;
  if (timeout) setTimeout(() => { if (token === bannerToken) el.hidden = true; }, timeout);
}
app.banner = banner;

/** Hides the banner if it is the one tagged so. */
function clearBanner(tag) {
  if (bannerTag === tag) $('banner').hidden = true;
}

app.select = (id, reveal) => {
  app.selected = id && E.find(app.edits, id) ? id : null;
  if (app.selected && activeTab !== 'edits') showTab('edits');
  else renderPanel('edits');
  if (reveal && app.selected) app.zoomToEdit(app.selected);
  map.requestRender();
  app.profiles.requestRender();
};

/** The frame points of an edit (for zoom-to and its s range). */
function editFramePoints(id) {
  const f = E.find(app.edits, id);
  const t = app.primary;
  if (!f || !t) return [];
  const pts = [];
  for (const hd of E.handles(f.kind, f.edit)) {
    const g = E.handlePoint(f.edit, hd);
    if (g) pts.push(gridToFrame(t.origin, g));
  }
  return pts;
}

app.zoomToEdit = (id) => {
  const pts = editFramePoints(id);
  if (!pts.length) return;
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
  for (const [x, y] of pts) { x0 = Math.min(x0, x); y0 = Math.min(y0, y); x1 = Math.max(x1, x); y1 = Math.max(y1, y); }
  const pad = Math.max(30, 0.3 * Math.max(x1 - x0, y1 - y0));
  map.fit([x0 - pad, y0 - pad, x1 + pad, y1 + pad]);
};

/** The selected edit's (or note's) s range on the shown build, for the profiles. */
app.selectedRange = () => {
  const t = app.primary;
  if (!t) return null;
  if (app.selected) {
    const f = E.find(app.edits, app.selected);
    if (!f) return null;
    const sOf = (g) => sOfGrid(t, g);
    let a, b;
    if (f.kind === 'kerb' || f.kind === 'runoff') { a = sOf(f.edit.from); b = sOf(f.edit.to); }
    else {
      const pts = E.handles(f.kind, f.edit).map((hd) => sOf(E.handlePoint(f.edit, hd))).filter((v) => v != null);
      if (!pts.length) return null;
      if (f.kind === 'elevation') {
        // Where it applies: its points and the blend either side.
        const blend = Number.isFinite(f.edit.blend) ? f.edit.blend : Ev.DEFAULT_BLEND;
        a = pts[0] - blend; b = pts[pts.length - 1] + blend;
        const L = t.length;
        return [((a % L) + L) % L, ((b % L) + L) % L];
      } else if (f.kind === 'edge' || f.kind === 'centreline' || f.kind === 'pit_lane') { a = pts[0]; b = pts[pts.length - 1]; if (deltaS(a, b, t.length) < 0) [a, b] = [b, a]; }
      else { a = pts[0] - 8; b = pts[0] + 8; }
    }
    return a == null || b == null ? null : [Math.max(0, a), Math.min(t.length, b)];
  }
  if (app.selectedFinding) {
    const f = app.findings.find((x) => x.id === app.selectedFinding);
    if (f) return [f.s_from, f.s_to];
  }
  if (app.selectedNote) {
    const n = app.notes.find((x) => x.id === app.selectedNote);
    if (n && n.s != null) return [Math.max(0, n.s - 6), Math.min(t.length, n.s + 6)];
  }
  return null;
};

// ---------------------------------------------------------------- notes

app.loadNotes = async () => {
  if (!app.track) return;
  try {
    const r = await api.notes(app.track.id);
    app.notes = Array.isArray(r) ? r : r.notes || [];
    app.notesAvailable = true;
    app.notesError = null;
  } catch (e) {
    app.notes = [];
    app.notesAvailable = false;
    app.notesError = e.missing ? null : `Cannot read the notes: ${e.message}`;
  }
  const open = app.notes.filter((n) => n.status !== 'resolved').length;
  $('notes-count').textContent = app.notesAvailable ? `${open}` : '';
  app.tools.renderToolbar();
  renderPanel('notes');
  map.requestRender();
};

app.selectNote = (id) => {
  app.selectedNote = id;
  if (id && activeTab !== 'notes') showTab('notes');
  else renderPanel('notes');
  map.requestRender();
  app.profiles.requestRender();
};

app.zoomToNote = (n) => {
  const t = app.primary;
  if (!t || !n.at) return;
  const [x, y] = gridToFrame(t.origin, n.at);
  map.setView(x, y, Math.max(map.scale, 2));
};

app.newNote = async (at, s) => {
  const text = h('textarea', { rows: 4, placeholder: 'What is wrong here? (the first line is the title)' });
  const ok = await modal(`Note at s ${s == null ? '–' : num(s, 0)}`, h('div', null,
    h('p', { class: 'mono muted' }, `E ${num(at[0], 2)}  N ${num(at[1], 2)} · as ${app.author}`), text),
  [{ label: 'Cancel', value: false }, { label: 'Pin note', value: () => text.value.trim(), class: 'primary' }]);
  if (!ok) return;
  try {
    const r = await api.addNote(app.track.id, { at, s, text: ok, author: app.author });
    await app.loadNotes();
    const id = r && (r.id || (r.note && r.note.id));
    if (id) app.selectNote(id);
    else showTab('notes');
  } catch (e) { app.error('Cannot pin the note', e); }
};

// ---------------------------------------------------------------- jobs

app.previewBuild = async () => {
  if (app.dirty && !(await app.save())) return;
  await startJob('preview', () => api.build(app.track.id, { target: 'preview', edits: true }));
};

app.robotLaps = async () => {
  await startJob('laps', () => api.lap(app.track.id, { build: 'preview', laps: 3 }));
};

app.apply = async () => {
  if (app.dirty && !(await app.save())) return;
  const ok = await modal('Apply the edits to data/?', h('div', null,
    h('p', null, 'This rebuilds ', h('span', { class: 'mono' }, app.track.file), ', its heightmap and scenery in ', h('span', { class: 'mono' }, 'data/'), ' from the recipe and the edits file.'),
    // Only a track the FF1600 envelope pins (Zandvoort) has frozen inputs (APE-427).
    app.track.frozen
      ? h('p', null, 'The FF1600 envelope\'s frozen track inputs change with it: ', h('span', { class: 'mono' }, 'cargo xtask envelope'), ' will need review, and saving the reference again needs Jacob\'s approval.')
      : h('p', null, 'No governed reference pins this track\'s files; its library entry\'s robot_lap window may need measuring again (', h('span', { class: 'mono' }, 'drive lap 3'), ').'),
    h('p', null, 'Preview first if you have not.')),
  [{ label: 'Cancel', value: false }, { label: 'Apply to data/', value: true, class: 'danger' }]);
  if (!ok) return;
  await startJob('apply', () => api.build(app.track.id, { target: 'apply', edits: true, confirm: true }));
};

let pollTimer = null;
async function startJob(purpose, start) {
  let r;
  try {
    r = await start();
  } catch (e) {
    if (e.missing) {
      if (purpose === 'laps') app.lapsAvailable = false; else app.buildsAvailable = false;
      app.buildsError = purpose === 'laps' ? null : 'Builds are not available on this server (no /build endpoint yet).';
    } else app.error(purpose === 'laps' ? 'Cannot start the laps' : 'Cannot start the build', e);
    renderPanel('build');
    return;
  }
  const job = r && typeof r.job === 'object' ? r.job : { id: r && (r.job || r.id) };
  app.activeJob = { status: 'running', log: [], ...job, purpose, t0: Date.now() };
  showTab('build');
  updateJobStatus();
  renderPanel('build');
  pollJob();
}

/** Polls the active job (every 500 ms without events, 2 s with them as a safety net). */
function pollJob() {
  clearTimeout(pollTimer);
  const j = app.activeJob;
  if (!j || j.status !== 'running' || !j.id) return;
  pollTimer = setTimeout(async () => {
    try { onJob(await api.job(j.id)); } catch { /* next time */ }
    pollJob();
  }, app.events === 'open' ? 2000 : 500);
}

/**
 * A job's state, from an event (`lines`: the output new since the last
 * event) or a poll (`log`: all of it).
 */
function onJob(job) {
  const j = app.activeJob;
  if (!j || !job || job.id !== j.id) return;
  const was = j.status;
  let log = j.log || [];
  if (Array.isArray(job.log)) log = job.log;
  else if (Array.isArray(job.lines) && job.lines.length) log = log.concat(job.lines);
  const { lines: _new, ...rest } = job;
  app.activeJob = { ...j, ...rest, log, purpose: j.purpose, t0: j.t0 };
  updateJobStatus();
  renderPanel('build');
  if (was === 'running' && job.status !== 'running') jobDone(app.activeJob);
}

async function jobDone(j) {
  const r = j.result || {};
  const name = j.purpose === 'apply' ? 'Apply' : j.purpose === 'laps' ? 'Robot laps' : 'Preview build';
  if (j.status === 'failed') {
    banner(`${name} failed: ${j.error || r.error || 'see the log in the Build tab'}`, [{ label: 'Show log', run: () => showTab('build') }], 0, 'error');
  }
  if (j.purpose === 'laps') {
    app.lastLap = { ...r, ok: j.status === 'ok', error: j.error, build: j.target };
  } else {
    app.lastBuild = { ...r, target: j.purpose === 'apply' ? 'apply' : 'preview', jobError: j.status === 'failed' ? j.error : null };
    if (j.status === 'ok' && r.ok !== false) {
      if (j.purpose === 'preview') {
        await reloadGeometry('preview');
        if (app.geo.preview) setBuild('preview');
      } else {
        await reloadGeometry('current');
        await loadPreview();
        updateBuildToggle();
      }
      tiles.reset();
    }
  }
  renderPanel('edits');
  renderPanel('build');
  map.requestRender();
}

function updateJobStatus() {
  const el = $('job-status');
  const j = app.activeJob;
  el.className = 'mono muted';
  if (!j) { el.textContent = app.events === 'down' ? 'events: reconnecting' : ''; return; }
  const name = j.purpose === 'apply' ? 'apply' : j.purpose === 'laps' ? 'laps' : 'preview';
  const secs = ((j.finished ? Date.parse(j.finished) : Date.now()) - (Date.parse(j.started) || j.t0)) / 1000;
  el.textContent = `${name}: ${j.status}${Number.isFinite(secs) ? ` ${secs.toFixed(0)} s` : ''}`;
  el.classList.toggle('running', j.status === 'running');
  el.classList.toggle('failed', j.status === 'failed');
}
setInterval(() => { if (app.activeJob && app.activeJob.status === 'running') { updateJobStatus(); } }, 1000);

// ---------------------------------------------------------------- events

function onEvent(ev) {
  if (!ev || !app.track) return;
  switch (ev.type) {
    case 'edits': if (ev.track === app.track.id) editsChangedOutside(); break;
    case 'notes': if (ev.track === app.track.id) app.loadNotes(); break;
    case 'job': onJob(ev.job); break;
    case 'build':
      if (ev.track === app.track.id && !(app.activeJob && app.activeJob.status === 'running')) reloadGeometry(ev.build || 'preview');
      break;
    default: break;
  }
}

/** Without events: notes every 15 s while the page is visible. */
function startFallbackPolling() {
  setInterval(() => {
    if (document.visibilityState === 'visible' && app.notesAvailable) app.loadNotes();
  }, 15000);
}

// ---------------------------------------------------------------- chrome

function showTab(name) {
  if (!panels[name]) name = 'inspect';
  activeTab = name;
  store.set('tab', name);
  for (const b of $('tabs').querySelectorAll('button')) b.classList.toggle('on', b.dataset.tab === name);
  for (const k of Object.keys(panels)) $(`tab-${k}`).classList.toggle('on', k === name);
  panels[name].render();
}
app.showTab = showTab;

function renderAll() {
  map.requestRender();
  app.profiles.requestRender();
  updateSaveState();
  panels[activeTab].render();
}

function renderLayersMenu() {
  const menu = $('layers-menu');
  const rows = [h('h3', null, 'Map layers')];
  for (const l of TILE_LAYERS) {
    const st = app.layers[l.key];
    const err = app.layerState[l.key];
    rows.push(h('div', { class: `row${err ? ' unavailable' : ''}`, title: err || '' },
      h('label', null, h('input', { type: 'checkbox', checked: st.on, disabled: !!err, onchange: (e) => { st.on = e.target.checked; map.requestRender(); scheduleHash(); } }), l.label, err ? h('span', { class: 'muted' }, ' – n/a') : null),
      h('input', { type: 'range', min: 0, max: 100, value: Math.round(st.op * 100), disabled: !!err, oninput: (e) => { st.op = e.target.value / 100; e.target.nextSibling.textContent = `${e.target.value}`; map.requestRender(); scheduleHash(); } }),
      h('span', { class: 'mono' }, `${Math.round(st.op * 100)}`)));
  }
  rows.push(h('h3', null, 'Overlays'));
  for (const o of OVERLAYS) {
    rows.push(h('div', { class: 'row' }, h('label', null,
      h('input', { type: 'checkbox', checked: app.show[o.key], onchange: (e) => { app.show[o.key] = e.target.checked; map.requestRender(); scheduleHash(); } }),
      h('span', null, o.colour.map((c) => h('span', { class: 'swatch', style: { background: c, marginRight: '1px' } }))),
      o.label)));
  }
  fill(menu, rows);
}

let mapBg = '#111315';
function applyTheme(theme) {
  document.documentElement.dataset.theme = theme;
  store.set('theme', theme);
  mapBg = getComputedStyle(document.documentElement).getPropertyValue('--map-bg').trim() || '#111315';
  map.requestRender();
  if (app.profiles) app.profiles.requestRender();
}

function restoreSizes() {
  const ws = $('workspace');
  const pw = store.get('panelWidth', null), ph = store.get('profileHeight', null);
  if (pw) ws.style.setProperty('--panel-w', `${pw}px`);
  if (ph) ws.style.setProperty('--profile-h', `${ph}px`);
}

function bindSplitter(el, axis) {
  const ws = $('workspace');
  el.addEventListener('pointerdown', (ev) => {
    el.setPointerCapture(ev.pointerId);
    el.classList.add('dragging');
    const r = ws.getBoundingClientRect();
    const move = (e) => {
      if (axis === 'x') {
        const w = Math.max(260, Math.min(r.width - 300, r.right - e.clientX));
        ws.style.setProperty('--panel-w', `${w}px`);
        store.set('panelWidth', Math.round(w));
      } else {
        const hgt = Math.max(90, Math.min(r.height - 160, r.bottom - e.clientY));
        ws.style.setProperty('--profile-h', `${hgt}px`);
        store.set('profileHeight', Math.round(hgt));
      }
    };
    const up = () => {
      el.classList.remove('dragging');
      el.removeEventListener('pointermove', move);
      el.removeEventListener('pointerup', up);
    };
    el.addEventListener('pointermove', move);
    el.addEventListener('pointerup', up);
  });
}

function toggleLayersMenu(force) {
  const menu = $('layers-menu');
  const open = force ?? menu.hidden;
  if (open) {
    const r = $('layers-btn').getBoundingClientRect();
    menu.style.left = `${r.left}px`;
    menu.style.top = `${r.bottom}px`;
  }
  menu.hidden = !open;
}

function goto() {
  const v = parseFloat($('goto-s').value);
  const t = app.primary;
  if (!Number.isFinite(v) || !t) return;
  app.centreOnS(((v % t.length) + t.length) % t.length);
}

async function settings() {
  const author = h('input', { type: 'text', value: app.author });
  const ok = await modal('Settings', h('div', null,
    h('label', null, 'Author for notes and replies'), author,
    h('p', { class: 'muted' }, 'Replies by anyone else show as an agent\'s.')),
  [{ label: 'Cancel', value: false }, { label: 'Save', value: true, class: 'primary' }]);
  if (!ok) return;
  app.author = author.value.trim() || 'jacob';
  store.set('author', app.author);
  renderPanel('notes');
}

function help() {
  const groups = [
    ['Map', [['Drag, Shift+drag', 'pan'], ['Wheel', 'zoom about the cursor'], ['+ / −', 'zoom in / out'], ['Arrows', 'pan'],
      ['F, Home', 'whole lap'], ['G', 'go to a lap distance'], ['P', 'current / preview build'], ['L', 'layers and overlays'], ['Click', 'pin a station (Inspect)'], ['X', 'cross-section at the cursor (arrows step 1 m when it has focus)']]],
    ['Tools', [['V', 'select'], ['E', 'draw an edge (Tab swaps the side)'], ['C', 'draw a centreline stretch'], ['K', 'kerb: set or delete'],
      ['R', 'run-off: set or delete'], ['B', 'add a barrier'], ['D', 'delete a barrier'], ['S', 'trace a stand'], ['T', 'move the start line'], ['N', 'pin a note']]],
    ['Drawing', [['Enter, double-click', 'finish a line'], ['Backspace', 'drop the last point'], ['Esc', 'cancel, back to select'],
      ['Alt+click', 'add a point to the selected line'], ['Right-click', 'remove a point'], ['Delete', 'remove the selected edit']]],
    ['File', [['Ctrl+Z, Ctrl+Y', 'undo, redo'], ['Ctrl+S', 'save the edits'], ['?', 'this list']]],
  ];
  modal('Keyboard and mouse', h('div', { class: 'keys' }, groups.map(([title, keys]) => [h('h3', null, title), keys.map(([k, v]) => [h('kbd', null, k), h('span', null, v)])])), [{ label: 'Close', value: null }]);
}

function bindChrome() {
  $('track-picker').addEventListener('change', (e) => loadTrack(e.target.value));
  for (const b of $('build-toggle').querySelectorAll('button')) b.addEventListener('click', () => { setBuild(b.dataset.build); writeHash(); });
  $('layers-btn').addEventListener('click', (e) => { e.stopPropagation(); toggleLayersMenu(); });
  document.addEventListener('pointerdown', (e) => { if (!$('layers-dd').contains(e.target)) toggleLayersMenu(false); });
  $('btn-save').addEventListener('click', () => app.save());
  $('btn-preview').addEventListener('click', () => app.previewBuild());
  $('btn-laps').addEventListener('click', () => app.robotLaps());
  $('btn-apply').addEventListener('click', () => app.apply());
  $('btn-theme').addEventListener('click', () => applyTheme(document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark'));
  $('btn-settings').addEventListener('click', settings);
  $('btn-help').addEventListener('click', help);
  $('btn-fit').addEventListener('click', () => app.primary && map.fit(app.primary.bbox));
  $('btn-profile-reset').addEventListener('click', () => app.profiles.reset());
  $('btn-section').addEventListener('click', () => app.section.toggle());
  $('btn-3d').addEventListener('click', () => app.view3d.toggle());
  $('goto-s').addEventListener('keydown', (e) => { if (e.key === 'Enter') { goto(); e.target.blur(); } });
  for (const b of $('tabs').querySelectorAll('button')) b.addEventListener('click', () => showTab(b.dataset.tab));
  bindSplitter($('split-right'), 'x');
  bindSplitter($('split-bottom'), 'y');
  window.addEventListener('beforeunload', (e) => { if (app.dirty) { e.preventDefault(); e.returnValue = ''; } });
  document.addEventListener('keydown', onKey);
}

function onKey(ev) {
  const typing = /^(INPUT|TEXTAREA|SELECT)$/.test(ev.target.tagName);
  const ctrl = ev.ctrlKey || ev.metaKey;
  if (!$('modal').hidden || !$('viewer').hidden) return;
  if (ctrl && ev.key.toLowerCase() === 's') { ev.preventDefault(); app.save(); return; }
  if (typing) return;
  if (ctrl && ev.key.toLowerCase() === 'z' && !ev.shiftKey) { ev.preventDefault(); app.undo(); return; }
  if (ctrl && (ev.key.toLowerCase() === 'y' || (ev.key.toLowerCase() === 'z' && ev.shiftKey))) { ev.preventDefault(); app.redo(); return; }
  if (ctrl || ev.altKey) return;
  if (app.tools.key(ev)) { ev.preventDefault(); return; }
  const t = app.primary;
  const k = ev.key;
  const tool = { v: 'select', e: 'edge', c: 'centreline', k: 'kerb', r: 'runoff', b: 'barrier', d: 'barrier-delete', s: 'stand', t: 'start', z: 'elevation', n: 'note' }[k.toLowerCase()];
  if (tool) { app.tools.setTool(tool); ev.preventDefault(); return; }
  switch (k) {
    case 'f': case 'F': case 'Home': if (t) map.fit(t.bbox); break;
    case '+': case '=': map.zoomAt(1.5, map.w / 2, map.h / 2); break;
    case '-': case '_': map.zoomAt(1 / 1.5, map.w / 2, map.h / 2); break;
    case 'ArrowLeft': map.panBy(80, 0); break;
    case 'ArrowRight': map.panBy(-80, 0); break;
    case 'ArrowUp': map.panBy(0, 80); break;
    case 'ArrowDown': map.panBy(0, -80); break;
    case 'g': case 'G': $('goto-s').focus(); $('goto-s').select(); break;
    case 'p': case 'P': setBuild(app.build === 'current' ? 'preview' : 'current'); writeHash(); break;
    case 'l': case 'L': toggleLayersMenu(); break;
    case 'x': case 'X': app.section.toggle(); break;
    case '?': help(); break;
    case 'Delete':
      if (app.selected) { const id = app.selected; app.change(`delete ${id}`, (e) => E.remove(e, id)); app.select(null); }
      break;
    case 'Escape':
      if (app.view3d.on) app.view3d.toggle(false); // focus elsewhere than the 3D view
      else if (app.selected) app.select(null);
      else if (app.pinned != null) app.pinStation(null);
      break;
    default: return;
  }
  ev.preventDefault();
}

init();
