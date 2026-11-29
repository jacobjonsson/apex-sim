import { api, ApiError } from './api.js';
import { h, fill, store, modal, C } from './dom.js';
import * as L from './wizard-logic.js';

const STEPS = [
  ['find', 'Find'],
  ['lap', 'Lap'],
  ['sources', 'Sources'],
  ['recipe', 'Recipe'],
  ['fetch', 'Fetch'],
  ['build', 'Build'],
];

const COL = {
  lap: C.accent,
  suggest: '#c9cfd6',
  other: '#6b737d',
  pit: '#c9a25b',
  area: 'rgba(160, 168, 178, 0.13)',
  bad: '#cf6a5f',
  start: '#ffffff',
  hover: '#f4f4f4',
  hint: '#ffffff',
};

async function call(method, path, body) {
  const res = await fetch(path, {
    method,
    headers: body !== undefined ? { 'Content-Type': 'application/json' } : undefined,
    body: body !== undefined ? JSON.stringify(body) : undefined,
  }).catch((e) => { throw new ApiError(0, `the server does not answer (${e.message})`); });
  const data = (res.headers.get('content-type') || '').includes('json') ? await res.json().catch(() => null) : await res.text();
  if (!res.ok) throw new ApiError(res.status, data && data.error ? data.error : `${res.status} ${res.statusText}`, data);
  return data;
}

const wapi = {
  search: (q) => call('GET', `/api/wizard/search?q=${encodeURIComponent(q)}`),
  raceways: (bbox, refresh) => call('GET', `/api/wizard/raceways?bbox=${bbox.join(',')}${refresh ? '&refresh=1' : ''}`),
  lap: (bbox, q) => call('GET', `/api/wizard/lap?bbox=${bbox.join(',')}&start_node=${q.start_node}&via=${encodeURIComponent(q.via.join(','))}&avoid=${encodeURIComponent(q.avoid.join(','))}&pick=${q.pick}`),
  sources: (lat, lon) => call('GET', `/api/wizard/sources?lat=${lat}&lon=${lon}`),
  recipe: (body) => call('POST', '/api/wizard/recipe', body),
  plan: (id) => call('POST', `/api/wizard/${encodeURIComponent(id)}/fetch-plan`, {}),
  fetch: (id) => call('POST', `/api/wizard/${encodeURIComponent(id)}/fetch`, { confirm: true }),
};

function fresh() {
  return {
    step: 'find', q: '', place: null, box: null,
    order: [], expectedKm: null, startNode: null, start: null,
    mode: 'auto', hint: { start_node: '', via: '', avoid: '', pick: 'shortest' },
    pit: { mode: 'found', width: '' },
    terrain: null, opts: null,
    id: '', name: '', venue: '', layout: 'Grand Prix', country: '', notes: '', overwrite: false,
    written: null, plan: null, jobs: {},
  };
}

const S = Object.assign(fresh(), store.get('wizard', {}));
const M = { results: null, raceways: null, ways: new Map(), pieces: [], byWay: new Map(), parents: new Map(), hint: null, sources: null, check: null, checkKey: null, busy: {}, err: {}, logs: {}, asked: {}, timers: {} };
const save = () => store.set('wizard', S);

let root, body, stepsEl;

function el(id) { return document.getElementById(id); }

function init() {
  const link = h('link', { rel: 'stylesheet', href: 'wizard.css' });
  document.head.append(link);
  root = h('div', { id: 'wizard', tabindex: '-1', hidden: true });
  stepsEl = h('nav', { class: 'wz-steps' });
  body = h('div', { class: 'wz-body' });
  root.append(
    h('header', { class: 'wz-head' },
      h('span', { class: 'brand' }, 'New track'),
      stepsEl,
      h('span', { class: 'spacer' }),
      h('button', { title: 'Forget the choices and begin again', onclick: startOver }, 'Start over'),
      h('button', { title: 'Back to the editor (the choices are kept)', onclick: close }, 'Close')),
    body);
  root.addEventListener('keydown', (e) => { if (e.key === 'Escape' && el('modal').hidden) close(); e.stopPropagation(); });
  document.body.append(root);
  const btn = el('btn-new-track');
  if (btn) btn.addEventListener('click', open);
  window.trackWizard = {
    open, close, state: S, mem: M, go,
    wayPoint: (id) => {
      const w = M.ways.get(String(id)) || (M.byWay.get(Number(id)) || [])[0];
      if (!w || !canvas) return null;
      const r = canvas.getBoundingClientRect();
      const m = midpoint(w.xy);
      const [x, y] = toScreen(m.p, r);
      return [Math.round(r.left + x), Math.round(r.top + y)];
    },
  };
}

function open() {
  root.hidden = false;
  root.focus();
  go(S.step);
}

function close() {
  root.hidden = true;
  for (const t of Object.values(M.timers)) clearTimeout(t);
}

async function startOver() {
  const ok = await modal('Start over', h('p', null, 'Forget the circuit, lap, source and recipe chosen here? Files already written stay.'), [
    { label: 'Keep them', value: false }, { label: 'Start over', value: true, class: 'danger' }]);
  if (!ok) return;
  Object.keys(S).forEach((k) => delete S[k]);
  Object.assign(S, fresh());
  Object.assign(M, { results: null, raceways: null, ways: new Map(), sources: null, check: null, checkKey: null, err: {}, logs: {}, asked: {} });
  save();
  go('find');
}

function reachable() {
  const lap = lapState();
  return {
    find: true,
    lap: !!S.place,
    sources: !!S.place,
    recipe: !!(S.place && S.terrain && lap && !lap.recipe.error),
    fetch: !!S.written,
    build: !!S.written,
  };
}

function go(step) {
  S.step = step;
  save();
  if (S.place && S.box && !M.raceways && step !== 'find' && step !== 'lap') {
    if (M.err.raceways) {
      page(h('h2', null, 'The raceway ways'), errBox('raceways'), h('div', { class: 'wz-actions' },
        h('button', { onclick: () => { M.err.raceways = null; go(step); } }, 'Try again'),
        h('button', { onclick: () => go('lap') }, 'Back: the lap')));
      return;
    }
    if (!M.busy.raceways) loadRaceways(false).then(() => { if (S.step === step) go(step); });
    page(h('p', { class: 'wz-muted' }, 'Loading the raceway ways…'));
    return;
  }
  const r = reachable();
  fill(stepsEl, STEPS.map(([k, label], i) => h('button', {
    class: `${k === step ? 'on' : ''} ${doneStep(k) ? 'done' : ''}`,
    disabled: !r[k],
    onclick: () => go(k),
  }, h('span', { class: 'n' }, String(i + 1)), label)));
  const render = { find: findPage, lap: lapPage, sources: sourcesPage, recipe: recipePage, fetch: fetchPage, build: buildPage }[step] || findPage;
  render();
}

function doneStep(k) {
  switch (k) {
    case 'find': return !!S.place;
    case 'lap': { const l = lapState(); return !!(l && !l.recipe.error); }
    case 'sources': return !!S.terrain;
    case 'recipe': return !!S.written;
    case 'fetch': return S.jobs.fetch && S.jobs.fetch.status === 'ok';
    case 'build': return S.jobs.apply && S.jobs.apply.status === 'ok';
    default: return false;
  }
}

const page = (...children) => fill(body, h('div', { class: 'wz-page' }, children));
const errBox = (key) => (M.err[key] ? h('div', { class: 'wz-box fail mono' }, M.err[key]) : null);
const next = (label, step, enabled = true) => h('button', { class: 'primary', disabled: !enabled, onclick: () => go(step) }, label);
const yesNo = (v) => !!v;

function findPage() {
  const input = h('input', { type: 'text', class: 'wide', value: S.q, placeholder: 'Circuit name: Brands Hatch, Circuit Paul Ricard, Spa…', onkeydown: (e) => { if (e.key === 'Enter') doSearch(input.value); } });
  const res = M.results;
  const row = (p) => h('tr', { class: `pick ${S.place && S.place.osm_id === p.osm_id && S.place.osm_type === p.osm_type ? 'on' : ''}`, onclick: () => pickPlace(p) },
    h('td', null, h('div', null, p.name), h('div', { class: 'wz-muted' }, p.display_name)),
    h('td', { class: 'mono' }, `${p.category}=${p.type}`),
    h('td', { class: 'mono' }, p.country_code || '–'),
    h('td', null, p.why || h('span', { class: 'wz-muted' }, '–')),
    h('td', { class: 'num' }, `${p.lat.toFixed(4)}, ${p.lon.toFixed(4)}`));
  const head = h('tr', null, h('th', null, 'Name'), h('th', null, 'OSM'), h('th', null, 'Country'), h('th', null, 'Why it counts'), h('th', { class: 'num' }, 'Lat, lon'));
  page(
    h('h2', null, 'Find the circuit'),
    h('p', null, 'Searches OpenStreetMap (Nominatim, at most a request a second) for motor-racing places by name; answers are kept in out/track-editor/wizard/cache, so a search again does not ask again.'),
    h('div', { class: 'wz-row' }, input, h('button', { class: 'primary', disabled: !!M.busy.search, onclick: () => doSearch(input.value) }, M.busy.search ? 'Searching…' : 'Search')),
    errBox('search'),
    res ? [
      h('p', { class: 'wz-muted' }, `${res.results.length} motor-racing place${res.results.length === 1 ? '' : 's'} for "${res.q}"${res.cached ? ' (from the cache)' : ''}. ${res.source}.`),
      res.results.length ? h('table', { class: 'wz-table' }, h('thead', null, head), h('tbody', null, res.results.map(row))) : h('div', { class: 'wz-box warn' }, 'No motor-racing place by that name: try the circuit\'s own name, or pick from the other places below.'),
      res.others.length ? h('details', { style: { marginTop: '8px' } }, h('summary', { class: 'wz-muted' }, `${res.others.length} other places (not tagged as motor racing)`),
        h('table', { class: 'wz-table' }, h('thead', null, head), h('tbody', null, res.others.map(row)))) : null,
    ] : null,
    S.place ? h('div', { class: 'wz-actions' }, h('span', { class: 'wz-muted' }, `Chosen: ${S.place.name}`), h('span', { class: 'spacer' }), next('Next: the lap', 'lap')) : null,
  );
  if (!res) input.focus();
}

async function doSearch(q) {
  q = q.trim();
  if (!q) return;
  S.q = q; save();
  M.busy.search = true; M.err.search = null; findPage();
  try {
    M.results = await wapi.search(q);
  } catch (e) {
    M.err.search = e.message;
  }
  M.busy.search = false;
  if (S.step === 'find') findPage();
}

function pickPlace(p) {
  const same = S.place && S.place.osm_id === p.osm_id && S.place.osm_type === p.osm_type;
  S.place = p;
  if (!same) {
    const bb = p.bbox || [p.lat - 0.005, p.lon - 0.008, p.lat + 0.005, p.lon + 0.008];
    const small = L.metres([bb[0], bb[1]], [bb[2], bb[3]]) < 400;
    S.box = L.growBox(bb, small ? 1500 : 300);
    Object.assign(S, { order: [], startNode: null, start: null, mode: 'auto', terrain: null, opts: null, written: null, plan: null, jobs: {}, overwrite: false, replaceFar: false });
    S.name = p.name;
    S.venue = p.name.replace(/^(circuit|autodromo|autódromo)\s+(de\s+|du\s+|of\s+)?/i, '').replace(/\s+(circuit|raceway)$/i, '') || p.name;
    S.country = p.country_code || '';
    S.id = '';
    M.raceways = null; M.ways = new Map(); M.hint = null; M.sources = null; M.check = null;
  }
  save();
  go('lap');
}

const view = { cx: 0, cy: 0, scale: 1, proj: null, fitted: false };
let canvas = null, hover = null, placing = false;

const splitList = (s) => String(s || '').split(',').map((x) => x.trim()).filter(Boolean);

function hintQuery() {
  return { start_node: Number(S.hint.start_node) || (S.startNode != null ? Number(S.startNode) : 0), via: splitList(S.hint.via), avoid: splitList(S.hint.avoid), pick: S.hint.pick };
}

function hintKey() {
  return JSON.stringify([S.box, hintQuery()]);
}

function hintAnswer() {
  return M.hint && M.hint.key === hintKey() ? M.hint : null;
}

function resolveHint() {
  if (S.mode !== 'hint' || !S.box || !M.raceways) return;
  const key = hintKey();
  if (M.hint && M.hint.key === key) return;
  const q = hintQuery();
  if (!q.start_node) { M.hint = { key, error: 'no start node' }; return; }
  M.hint = { key, busy: true };
  wapi.lap(S.box, q)
    .then((data) => { if (M.hint && M.hint.key === key) M.hint = { key, data }; })
    .catch((e) => { if (M.hint && M.hint.key === key) M.hint = { key, error: e.message }; })
    .finally(() => { if (S.step === 'lap') refreshSide(); go2nav(); });
}

function routeOf(lap) {
  const names = [];
  for (const l of lap.legs) { const n = (M.ways.get(l.key ?? l.id) || {}).name; if (n && names[names.length - 1] !== n) names.push(n); }
  return { points: lap.points, length: lap.length, closed: lap.closed, names: names.join(', ') };
}

function lapState() {
  const startNode = S.startNode != null ? Number(S.startNode) : null;
  const lap = S.order.length ? L.chainLap(M.ways, S.order) : null;
  if (S.mode === 'hint') {
    const q = hintQuery();
    const recipe = { mode: 'hint', start_node: q.start_node || null, hint: { via: q.via, avoid: q.avoid, pick: q.pick }, ...(S.start ? { start: S.start } : {}) };
    const a = hintAnswer();
    if (!q.start_node) recipe.error = 'the layout hint needs a start node on the lap';
    else if (!M.raceways) recipe.error = 'the raceways are not loaded';
    else if (!a || a.busy) recipe.error = 'finding the loop the layout hint gives…';
    else if (a.error) recipe.error = `the layout hint: ${a.error}`;
    const route = a && a.data ? { points: a.data.points, length: a.data.length, closed: true, names: a.data.names } : null;
    return { lap, recipe, route, resolved: a && a.data ? a.data : null };
  }
  if (!lap) return null;
  const recipe = M.ways.size ? L.lapRecipe(lap, M.ways, { startNode, start: S.start }) : { error: 'the raceways are not loaded' };
  return { lap, recipe, route: routeOf(lap), resolved: null };
}

function project() {
  for (const w of M.raceways.ways) w.xy = w.points.map(([a, b]) => view.proj.toXY(a, b));
  M.pieces = L.splitWays(M.raceways.ways);
  M.byWay = L.piecesByWay(M.pieces);
  M.parents = new Map(M.raceways.ways.map((w) => [w.id, w]));
  M.ways = new Map(M.pieces.map((p) => [p.key, p]));
  S.order = L.normalizeOrder(S.order, M.pieces, M.byWay);
}

async function loadRaceways(refresh) {
  M.busy.raceways = true; M.err.raceways = null;
  if (S.step === 'lap') lapPage();
  try {
    M.raceways = await wapi.raceways(S.box, refresh);
    const p = S.place;
    view.proj = L.projection(p.lat, p.lon);
    project();
    view.fitted = false;
    const sug = M.raceways.suggestion;
    if (!S.order.length && sug.lap) {
      S.order = L.candidateOrder(pickCandidate(sug.candidates), M.byWay);
      if (sug.start_finish) S.startNode = sug.start_finish.id;
    }
    S.pitMapped = sug.pit.length;
    M.hint = null;
    resolveHint();
    if (S.startNode == null && sug.start_finish) S.startNode = sug.start_finish.id;
    save();
  } catch (e) {
    M.err.raceways = e.message;
  }
  M.busy.raceways = false;
  if (S.step === 'lap') lapPage();
}

function pickCandidate(cands) {
  if (!cands || !cands.length) return null;
  const exp = Number(S.expectedKm);
  if (!(exp > 0)) return cands[0];
  return cands.reduce((a, b) => (Math.abs(b.length / 1000 - exp) < Math.abs(a.length / 1000 - exp) ? b : a));
}

function lapPage() {
  const wrap = h('div', { class: 'wz-map' });
  canvas = h('canvas', { tabindex: '0' });
  const readout = h('div', { class: 'floating readout mono', id: 'wz-readout' });
  wrap.append(canvas, readout,
    h('div', { class: 'floating legend' },
      h('i', { style: { background: COL.lap } }), h('span', null, 'lap (picked, in order)'),
      h('i', { style: { background: `repeating-linear-gradient(90deg, ${COL.suggest} 0 5px, transparent 5px 8px)` } }), h('span', null, 'suggested loop'),
      h('i', { style: { background: `repeating-linear-gradient(90deg, ${COL.pit} 0 5px, transparent 5px 8px)` } }), h('span', null, 'pit lane'),
      h('i', { style: { background: COL.other } }), h('span', null, 'other raceway (dots: where it is cut)'),
      S.mode === 'hint' ? [h('i', { style: { background: `repeating-linear-gradient(90deg, ${COL.hint} 0 4px, transparent 4px 8px)` } }), h('span', null, 'the layout hint\'s loop')] : null,
      h('i', { style: { background: COL.bad } }), h('span', null, 'does not join')),
    h('div', { class: 'floating credit' }, '© OpenStreetMap contributors (Overpass API)'),
    h('div', { class: 'floating tools' },
      h('button', { class: placing ? 'on' : '', title: 'Click on the lap to put the start/finish line there', onclick: () => { placing = !placing; lapPage(); } }, placing ? 'Click the lap…' : 'Place start line'),
      h('button', { onclick: () => { view.fitted = false; draw(); } }, 'Fit')));
  const side = h('div', { class: 'wz-side' }, lapSide());
  fill(body, h('div', { class: 'wz-lap' }, wrap, side));
  bindMap(canvas);
  if (!M.raceways && !M.busy.raceways && !M.err.raceways && S.box) { loadRaceways(false); return; }
  if (M.raceways && !view.proj) { view.proj = L.projection(S.place.lat, S.place.lon); project(); }
  resolveHint();
  requestAnimationFrame(draw);
}

function lapSide() {
  if (M.busy.raceways) return h('p', { class: 'wz-muted' }, 'Asking Overpass for the raceway ways… (when it is busy, the server asks again for up to a minute)');
  if (M.err.raceways) return [errBox('raceways'), h('button', { onclick: () => loadRaceways(true) }, 'Try again')];
  if (!M.raceways) return h('p', { class: 'wz-muted' }, 'No raceways yet.');
  const R = M.raceways;
  const sug = R.suggestion;
  const st = lapState();
  const lap = st && st.lap;
  const exp = Number(S.expectedKm) > 0 ? Number(S.expectedKm) : null;
  const lc = lap ? L.lengthCheck(lap.length, exp) : null;
  const counts = { raceway: 0, pit: 0, area: 0 };
  for (const w of R.ways) counts[w.role] = (counts[w.role] || 0) + 1;
  const orderKey = S.order.join(',');
  const yes = (b, t = 'yes', f = 'no') => h('span', { class: b ? 'wz-ok' : 'wz-fail' }, b ? t : f);
  return [
    h('h3', null, S.place.name),
    h('p', { class: 'wz-muted' }, `${counts.raceway} raceway ways, ${counts.pit} pit lane, ${counts.area} areas${R.cached ? ' (from the cache)' : ''}.`),
    h('div', { class: 'wz-row' },
      h('button', { class: 'small', title: 'Ask Overpass again over a box 50 % larger (when the lap runs out of it)', onclick: () => { S.box = L.growBox(S.box, 0.25 * L.metres([S.box[0], S.box[1]], [S.box[2], S.box[1]])); save(); loadRaceways(false); } }, 'Larger box'),
      h('button', { class: 'small', title: 'Ask Overpass again (OpenStreetMap changes)', onclick: () => loadRaceways(true) }, 'Refresh')),
    sug.notes.length ? h('div', { class: 'wz-box warn' }, sug.notes.map((n) => h('div', null, n))) : null,

    h('h3', null, 'Expected length'),
    h('div', { class: 'wz-row' },
      h('input', { type: 'number', step: '0.001', min: '0', value: S.expectedKm ?? '', placeholder: 'km', style: { width: '90px' }, oninput: (e) => { S.expectedKm = e.target.value; save(); refreshSide(); } }),
      h('span', { class: 'wz-muted' }, 'km, published (picks the nearest loop)'),
      sug.candidates.length ? h('button', { class: 'small', onclick: () => { S.order = L.candidateOrder(pickCandidate(sug.candidates), M.byWay); save(); lapPage(); } }, 'Pick nearest') : null),

    h('h3', null, `Loops found (${sug.candidates.length})`),
    h('div', { class: 'wz-cands' }, sug.candidates.map((c) => h('div', {
      class: `wz-cand ${L.candidateOrder(c, M.byWay).join(',') === orderKey ? 'on' : ''}`,
      title: `${c.names}\nfrom ${c.from === 'start_finish' ? 'the start/finish node' : 'the ways'}`,
      onclick: () => { S.order = L.candidateOrder(c, M.byWay); if (c.from === 'start_finish') S.startNode = c.start_node; save(); lapPage(); },
    }, h('span', { class: 'num' }, `${(c.length / 1000).toFixed(3)} km`), h('span', { class: 'names' }, c.names)))),

    h('h3', null, 'Lap, in driving order'),
    h('p', { class: 'wz-muted' }, 'Click ways on the map to add them at the end or take them out. A way is cut where another way leaves or joins it, so a lap can leave it part-way (a chicane off a straight).'),
    lap ? h('div', { class: 'wz-legs' }, lap.legs.map((g, k) => {
      const w = M.ways.get(g.key);
      const part = w && w.parts > 1 ? ` (part ${w.part} of ${w.parts})` : '';
      return h('div', { class: `wz-leg ${lap.breaks.includes(k) ? 'break' : ''}`, onmouseenter: () => { hover = g.key; draw(); }, onmouseleave: () => { hover = null; draw(); } },
        h('span', { class: 'num' }, String(k + 1)),
        h('span', { class: 'name', title: `way ${g.id}${part}` }, `${w && w.name ? w.name : `way ${g.id}`}${part}`),
        h('span', { class: 'num' }, w ? `${Math.round(L.polylineLength(w.points))} m` : '–'),
        h('span', { title: g.reversed ? 'driven against the way\'s direction' : '' }, g.reversed ? '↶' : ''),
        h('button', { title: 'Take it out', onclick: () => { S.order = S.order.filter((x) => x !== g.key); save(); lapPage(); } }, '×'));
    })) : h('p', { class: 'wz-muted' }, 'None picked.'),
    lap ? h('div', { class: 'wz-checks' },
      h('span', { class: 'k' }, 'Joined'), lap.chained ? yes(true) : h('span', { class: 'wz-fail' }, lap.missing.length ? `no: way ${lap.missing.join(', ')} not loaded` : `no: at ${lap.breaks.map((k) => `#${k + 1}`).join(', ')}`),
      h('span', { class: 'k' }, 'Closed'), yes(lap.closed),
      h('span', { class: 'k' }, 'Length'), h('span', { class: 'mono' }, `${(lap.length / 1000).toFixed(3)} km`,
        lc ? h('span', { class: lc.ok ? 'wz-ok' : 'wz-warn' }, ` (${lc.diff >= 0 ? '+' : '−'}${Math.abs(lc.diff * 100).toFixed(1)} % of ${exp.toFixed(3)})`) : null),
      h('span', { class: 'k' }, 'Backwards'), h('span', { class: lap.against.length ? 'wz-fail' : '' }, lap.reversed ? `${lap.reversed} way${lap.reversed > 1 ? 's' : ''}${lap.against.length ? ', against one-way' : ''}` : 'none')) : null,

    h('h3', null, 'Start/finish line'),
    sug.start_finish ? h('p', null, `Tagged node ${sug.start_finish.id} (raceway=${sug.start_finish.raceway}).`) : h('p', { class: 'wz-muted' }, 'No node is tagged raceway=start-finish here.'),
    S.start ? h('p', { class: 'mono' }, `Placed by hand at ${S.start[0].toFixed(6)}, ${S.start[1].toFixed(6)} `, h('button', { class: 'small', onclick: () => { S.start = null; save(); lapPage(); } }, 'Clear')) : null,
    h('div', { class: 'wz-row' }, h('button', { class: placing ? 'on' : '', onclick: () => { placing = !placing; lapPage(); } }, placing ? 'Click the lap…' : 'Place start line')),

    h('h3', null, 'In the recipe'),
    h('div', { class: 'seg' },
      h('button', { class: S.mode !== 'hint' ? 'on' : '', onclick: () => { S.mode = 'auto'; save(); refreshSide(); } }, 'Ways in order'),
      h('button', { class: S.mode === 'hint' ? 'on' : '', title: 'The importer finds the lap from a node and which ways to go through', onclick: () => { prefillHint(); S.mode = 'hint'; save(); refreshSide(); } }, 'Start node + layout hint')),
    S.mode === 'hint' ? h('div', { class: 'wz-form', style: { marginTop: '6px' } },
      h('label', null, 'Start node'), h('input', { type: 'text', class: 'mono', value: S.hint.start_node, oninput: (e) => { S.hint.start_node = e.target.value; save(); } , onchange: refreshSide }),
      h('label', null, 'Via'), h('input', { type: 'text', value: S.hint.via, placeholder: 'names or way ids, commas', oninput: (e) => { S.hint.via = e.target.value; save(); }, onchange: refreshSide }),
      h('label', null, 'Avoid'), h('input', { type: 'text', value: S.hint.avoid, placeholder: 'names or way ids', oninput: (e) => { S.hint.avoid = e.target.value; save(); }, onchange: refreshSide }),
      h('label', null, 'Pick'), h('select', { onchange: (e) => { S.hint.pick = e.target.value; save(); refreshSide(); } },
        ['shortest', 'longest'].map((p) => h('option', { value: p, selected: S.hint.pick === p }, `the ${p} such loop`)))) : null,
    S.mode === 'hint' ? hintResult(st, exp) : null,
    st ? (st.recipe.error ? h('div', { class: 'wz-box fail' }, st.recipe.error)
      : h('pre', { class: 'wz-toml' }, recipeLapText(st.recipe))) : null,

    h('h3', null, 'Pit lane'),
    h('p', { class: 'wz-muted' }, sug.pit.length ? `Mapped: ${sug.pit.map((id) => (M.parents.get(id) && M.parents.get(id).name) || id).join(', ')}.` : 'No pit-lane way is mapped here.'),
    h('div', { class: 'wz-form' },
      h('label', null, 'Pit lane'), h('select', { onchange: (e) => { S.pit.mode = e.target.value; save(); } },
        h('option', { value: 'found', selected: S.pit.mode === 'found' }, 'found by the importer'),
        h('option', { value: 'none', selected: S.pit.mode === 'none' }, 'none')),
      h('label', null, 'Width'), h('input', { type: 'number', step: '0.1', value: S.pit.width, placeholder: 'm (measured or 10)', oninput: (e) => { S.pit.width = e.target.value; save(); } })),
    !sug.pit.length && S.pit.mode !== 'none' ? h('div', { class: 'wz-box warn', style: { marginTop: '6px' } }, L.PIT_MISSING) : null,

    h('div', { class: 'wz-actions' }, h('span', { class: 'spacer' }), next('Next: terrain source', 'sources', !!(st && !st.recipe.error))),
  ];
}

function prefillHint() {
  const st = lapState();
  if (!st || !st.lap) return;
  const r = L.lapRecipe(st.lap, M.ways, { startNode: S.startNode != null ? Number(S.startNode) : null, start: S.start });
  if (!S.hint.start_node) S.hint.start_node = String(r.start_node || S.startNode || (st.lap.legs[0] && M.ways.get(st.lap.legs[0].key).nodes[1]) || '');
  if (!S.hint.via) S.hint.via = L.recipeWays(st.lap.legs).join(', ');
}

function hintResult(st, exp) {
  const a = hintAnswer();
  if (!a || a.busy) return h('p', { class: 'wz-muted' }, 'Finding the loop the layout hint gives, as the build will…');
  if (a.error) return null;
  const d = a.data;
  const lc = L.lengthCheck(d.length, exp);
  const useWays = () => { S.order = L.candidateOrder({ ways: d.ways }, M.byWay); S.mode = 'auto'; save(); lapPage(); };
  return h('div', { class: 'wz-box', style: { marginTop: '6px' } },
    h('div', null, h('b', null, 'The loop it gives: '), h('span', { class: 'mono' }, `${(d.length / 1000).toFixed(3)} km`),
      lc ? h('span', { class: lc.ok ? 'wz-ok' : 'wz-warn' }, ` (${lc.diff >= 0 ? '+' : '−'}${Math.abs(lc.diff * 100).toFixed(1)} % of ${exp.toFixed(3)})`) : null,
      `, the ${d.hint.pick} of ${d.loops.length} loop${d.loops.length === 1 ? '' : 's'} the hint allows${d.partial ? ', leaving a way part-way' : ''}; dashed white on the map.`),
    h('div', { class: 'wz-muted' }, d.names),
    d.recipe_ways ? h('div', { class: 'wz-row', style: { marginTop: '4px' } }, h('button', { class: 'small', title: 'Pick these ways in order (the recipe then lists them)', onclick: useWays }, 'Use as ways in order')) : null);
}

function recipeLapText(r) {
  const lines = [];
  if (r.ways) lines.push(`ways = [${r.ways.join(', ')}]`);
  if (r.start_node) lines.push(`start_node = ${r.start_node}`);
  if (r.hint) {
    const parts = [];
    if (r.hint.via.length) parts.push(`via = [${r.hint.via.map((v) => JSON.stringify(v)).join(', ')}]`);
    if (r.hint.avoid.length) parts.push(`avoid = [${r.hint.avoid.map((v) => JSON.stringify(v)).join(', ')}]`);
    if (r.hint.pick === 'longest') parts.push('pick = "longest"');
    if (parts.length) lines.push(`layout = { ${parts.join(', ')} }`);
  }
  if (r.start) lines.push(`start = [${r.start[0].toFixed(6)}, ${r.start[1].toFixed(6)}]`);
  return lines.join('\n');
}

function refreshSide() {
  resolveHint();
  const side = body.querySelector('.wz-side');
  if (side) {
    const top = side.scrollTop;
    fill(side, lapSide());
    side.scrollTop = top;
  }
  go2nav();
  draw();
}

function go2nav() {
  const r = reachable();
  stepsEl.querySelectorAll('button').forEach((b, i) => {
    const k = STEPS[i][0];
    b.disabled = !r[k];
    b.classList.toggle('done', !!doneStep(k));
  });
}

function fit() {
  if (!M.raceways || !canvas) return;
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
  for (const w of M.raceways.ways) for (const [x, y] of w.xy) { x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
  if (!Number.isFinite(x0)) { x0 = -500; x1 = 500; y0 = -500; y1 = 500; }
  const r = canvas.getBoundingClientRect();
  view.cx = (x0 + x1) / 2; view.cy = (y0 + y1) / 2;
  view.scale = Math.min(r.width / Math.max(50, x1 - x0), r.height / Math.max(50, y1 - y0)) * 0.9;
  view.fitted = true;
}

const toScreen = ([x, y], r) => [r.width / 2 + (x - view.cx) * view.scale, r.height / 2 - (y - view.cy) * view.scale];
const toWorld = (sx, sy, r) => [view.cx + (sx - r.width / 2) / view.scale, view.cy - (sy - r.height / 2) / view.scale];

function wayAt(sx, sy) {
  if (!M.raceways) return null;
  const r = canvas.getBoundingClientRect();
  const p = toWorld(sx, sy, r);
  let best = null, bd = 10 / view.scale;
  for (const w of M.pieces) {
    const d = L.distanceToPolyline(w.xy, p);
    if (d < bd) { bd = d; best = w; }
  }
  return best;
}

function bindMap(cv) {
  let drag = null;
  cv.addEventListener('pointerdown', (e) => { cv.setPointerCapture(e.pointerId); drag = { x: e.clientX, y: e.clientY, cx: view.cx, cy: view.cy, moved: false }; });
  cv.addEventListener('pointermove', (e) => {
    const r = cv.getBoundingClientRect();
    if (drag) {
      const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
      if (Math.abs(dx) + Math.abs(dy) > 3) drag.moved = true;
      view.cx = drag.cx - dx / view.scale; view.cy = drag.cy + dy / view.scale;
      draw();
      return;
    }
    const w = wayAt(e.clientX - r.left, e.clientY - r.top);
    const id = w ? w.key : null;
    const p = toWorld(e.clientX - r.left, e.clientY - r.top, r);
    const ll = view.proj ? view.proj.toLatLon(p[0], p[1]) : [0, 0];
    const ro = el('wz-readout');
    if (ro) ro.textContent = `${ll[0].toFixed(5)}, ${ll[1].toFixed(5)}${w ? `\nway ${w.id}${w.parts > 1 ? ` part ${w.part} of ${w.parts}` : ''}${w.name ? ` ${w.name}` : ''} ·${w.role}${w.oneway ? ' · one-way' : ''} · ${Math.round(L.polylineLength(w.points))} m` : ''}`;
    if (id !== hover) { hover = id; draw(); }
  });
  cv.addEventListener('pointerup', (e) => {
    const d = drag;
    drag = null;
    if (!d || d.moved) return;
    const r = cv.getBoundingClientRect();
    const sx = e.clientX - r.left, sy = e.clientY - r.top;
    if (placing) { placeStart(sx, sy); return; }
    const w = wayAt(sx, sy);
    if (w) { S.order = L.toggleWay(S.order, w.key); save(); refreshSide(); }
  });
  cv.addEventListener('wheel', (e) => {
    e.preventDefault();
    const r = cv.getBoundingClientRect();
    const sx = e.clientX - r.left, sy = e.clientY - r.top;
    const before = toWorld(sx, sy, r);
    view.scale *= Math.exp(-e.deltaY * 0.0015);
    view.scale = Math.max(0.01, Math.min(50, view.scale));
    const after = toWorld(sx, sy, r);
    view.cx += before[0] - after[0]; view.cy += before[1] - after[1];
    draw();
  }, { passive: false });
  new ResizeObserver(() => draw()).observe(cv);
}

function placeStart(sx, sy) {
  const st = lapState();
  if (!st || !st.route || !st.route.points.length) { placing = false; lapPage(); return; }
  const xy = st.route.points.map(([a, b]) => view.proj.toXY(a, b));
  const r = canvas.getBoundingClientRect();
  const q = L.nearestOnPolyline(xy, toWorld(sx, sy, r), st.route.closed);
  if (!q || q.d * view.scale > 40) return;
  const ll = view.proj.toLatLon(q.point[0], q.point[1]);
  S.start = [Math.round(ll[0] * 1e6) / 1e6, Math.round(ll[1] * 1e6) / 1e6];
  placing = false;
  save();
  lapPage();
}

function draw() {
  if (!canvas || !canvas.isConnected) return;
  const r = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  if (canvas.width !== Math.round(r.width * dpr) || canvas.height !== Math.round(r.height * dpr)) {
    canvas.width = Math.round(r.width * dpr); canvas.height = Math.round(r.height * dpr);
  }
  const g = canvas.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, r.width, r.height);
  if (!M.raceways || !view.proj) return;
  if (!view.fitted) fit();
  const st = lapState();
  const sug = M.raceways.suggestion;
  const inLap = new Map(S.order.map((id, k) => [id, k]));
  const sugIds = new Set(sug.lap ? L.candidateOrder(sug.lap, M.byWay) : []);
  const line = (pts, colour, width, dash = []) => {
    g.beginPath();
    pts.forEach((p, i) => { const [x, y] = toScreen(p, r); if (i) g.lineTo(x, y); else g.moveTo(x, y); });
    g.strokeStyle = colour; g.lineWidth = width; g.setLineDash(dash); g.lineJoin = 'round'; g.lineCap = 'round';
    g.stroke();
    g.setLineDash([]);
  };
  for (const w of M.raceways.ways) {
    if (w.role !== 'area') continue;
    g.beginPath();
    w.xy.forEach((p, i) => { const [x, y] = toScreen(p, r); if (i) g.lineTo(x, y); else g.moveTo(x, y); });
    g.fillStyle = COL.area; g.fill();
  }
  for (const w of M.pieces) {
    if (inLap.has(w.key)) continue;
    if (w.role === 'pit') line(w.xy, COL.pit, 2, [6, 4]);
    else if (sugIds.has(w.key)) line(w.xy, COL.suggest, 2, [7, 5]);
    else line(w.xy, COL.other, 2);
  }
  for (const w of M.pieces) {
    if (w.parts > 1 && w.part > 1) {
      const [x, y] = toScreen(w.xy[0], r);
      g.beginPath(); g.arc(x, y, 2.5, 0, 2 * Math.PI); g.fillStyle = COL.other; g.fill();
    }
  }
  if (st && st.lap) {
    const broken = new Set(st.lap.breaks.map((k) => st.lap.legs[k].key));
    st.lap.legs.forEach((leg, k) => {
      const w = M.ways.get(leg.key);
      if (!w) return;
      const col = broken.has(leg.key) ? COL.bad : COL.lap;
      line(w.xy, col, 4);
      const pts = leg.reversed ? [...w.xy].reverse() : w.xy;
      const mid = midpoint(pts);
      if (mid) {
        const [x, y] = toScreen(mid.p, r);
        const a = Math.atan2(-mid.dir[1], mid.dir[0]);
        g.save(); g.translate(x, y); g.rotate(a);
        g.beginPath(); g.moveTo(7, 0); g.lineTo(-4, -5); g.lineTo(-4, 5); g.closePath();
        g.fillStyle = col; g.fill(); g.restore();
        g.font = '11px "IBM Plex Mono", Consolas, monospace';
        g.fillStyle = '#e8ebee';
        g.fillText(String(k + 1), x + 8, y - 8);
      }
    });
  }
  if (hover != null && M.ways.get(hover)) line(M.ways.get(hover).xy, COL.hover, inLap.has(hover) ? 6 : 4);
  for (const n of M.raceways.nodes) {
    const [x, y] = toScreen(view.proj.toXY(n.lat, n.lon), r);
    const sf = sug.start_finish && sug.start_finish.id === n.id;
    g.beginPath(); g.arc(x, y, sf ? 5 : 3, 0, 2 * Math.PI);
    g.fillStyle = sf ? COL.start : '#9aa2ab'; g.fill();
    if (sf) { g.fillStyle = '#e8ebee'; g.font = '11px "IBM Plex Sans", sans-serif'; g.fillText('start/finish (tagged)', x + 8, y + 4); }
  }
  if (st && st.resolved && st.resolved.points.length > 1) {
    const xy = st.resolved.points.map(([a, b]) => view.proj.toXY(a, b));
    line([...xy, xy[0]], COL.hint, 2, [4, 4]);
  }
  if (S.start && st && st.route && st.route.points.length > 1) {
    const xy = st.route.points.map(([a, b]) => view.proj.toXY(a, b));
    const p = view.proj.toXY(S.start[0], S.start[1]);
    const q = L.nearestOnPolyline(xy, p, st.route.closed);
    if (q) {
      const a = xy[q.i], b = xy[(q.i + 1) % xy.length];
      const len = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1;
      const nx = -(b[1] - a[1]) / len, ny = (b[0] - a[0]) / len;
      const half = Math.max(8, 12 / view.scale * 1);
      line([[p[0] - nx * half, p[1] - ny * half], [p[0] + nx * half, p[1] + ny * half]], COL.start, 3);
      const [x, y] = toScreen(p, r);
      g.fillStyle = '#e8ebee'; g.font = '11px "IBM Plex Sans", sans-serif'; g.fillText('S/F', x + 10, y - 6);
    }
  }
  const nice = [10, 20, 50, 100, 200, 500, 1000, 2000];
  const m = nice.find((v) => v * view.scale > 70) || 2000;
  const px = m * view.scale;
  g.strokeStyle = '#c9cfd6'; g.lineWidth = 1; g.setLineDash([]);
  g.beginPath(); g.moveTo(r.width - 12 - px, r.height - 14); g.lineTo(r.width - 12 - px, r.height - 10); g.lineTo(r.width - 12, r.height - 10); g.lineTo(r.width - 12, r.height - 14); g.stroke();
  g.fillStyle = '#c9cfd6'; g.font = '11px "IBM Plex Mono", Consolas, monospace';
  g.fillText(m >= 1000 ? `${m / 1000} km` : `${m} m`, r.width - 12 - px, r.height - 18);
}

function midpoint(pts) {
  if (pts.length < 2) return null;
  let total = 0;
  for (let i = 1; i < pts.length; i++) total += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
  let s = total / 2;
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1], b = pts[i];
    const d = Math.hypot(b[0] - a[0], b[1] - a[1]);
    if (s <= d && d > 0) { const t = s / d; return { p: [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])], dir: [(b[0] - a[0]) / d, (b[1] - a[1]) / d] }; }
    s -= d;
  }
  return null;
}

function sourcePoint() {
  if (S.start) return S.start;
  const sf = M.raceways && M.raceways.suggestion.start_finish;
  if (sf) return [sf.lat, sf.lon];
  return [S.place.lat, S.place.lon];
}

async function sourcesPage() {
  const [lat, lon] = sourcePoint();
  const key = `${lat.toFixed(5)},${lon.toFixed(5)}`;
  if (!M.sources || M.sources.key !== key) {
    page(h('h2', null, 'Terrain source'), h('p', { class: 'wz-muted' }, 'Looking up the sources…'));
    try {
      M.sources = await wapi.sources(lat, lon);
      M.sources.key = key;
    } catch (e) {
      M.err.sources = e.message;
    }
    if (S.step !== 'sources') return;
  }
  const s = M.sources;
  if (!s) { page(h('h2', null, 'Terrain source'), errBox('sources')); return; }
  if (!s.sources.some((x) => x.id === S.terrain) && s.sources.length) chooseSource(s.sources[0], false);
  const chosen = s.sources.find((x) => x.id === S.terrain);
  const yes = (b) => h('span', { class: b ? 'wz-ok' : 'wz-muted' }, b ? 'yes' : 'no');
  page(
    h('h2', null, 'Terrain source'),
    h('p', null, `Sources whose region holds ${lat.toFixed(5)}, ${lon.toFixed(5)} (the ${S.start ? 'start line placed' : 'start/finish point'}). The source gives the ground heights, and where it has them the surface model (trees, buildings, barriers), the aerial photo and LiDAR intensity (asphalt edges, kerbs, run-off).`),
    s.missing.map((m) => h('div', { class: s.sources.length ? 'wz-box warn' : 'wz-box fail' }, m)),
    s.sources.map((x) => h('div', { class: `wz-source ${x.id === S.terrain ? 'on' : ''}`, onclick: () => { chooseSource(x, true); sourcesPage(); } },
      h('input', { type: 'radio', name: 'wz-src', checked: x.id === S.terrain }),
      h('div', null, h('span', { class: 'title mono' }, x.id), h('span', { class: 'wz-muted' }, ` · ${x.region.name}`)),
      h('table', { class: 'kv' },
        h('tr', null, h('td', null, 'Grid'), h('td', null, x.grid.name)),
        h('tr', null, h('td', null, 'Resolution'), h('td', { class: 'mono' }, x.resolution_m != null ? `${x.resolution_m} m` : '–')),
        h('tr', null, h('td', null, 'Ground'), h('td', null, x.dtm)),
        h('tr', null, h('td', null, 'Surface model'), h('td', null, x.dsm || h('span', { class: 'wz-muted' }, 'none'))),
        h('tr', null, h('td', null, 'Aerial photo'), h('td', null, yes(x.has_photo), x.photo_credit ? h('span', { class: 'wz-muted' }, ` · ${x.photo_credit}`) : null)),
        h('tr', null, h('td', null, 'LiDAR intensity'), h('td', null, yes(x.has_intensity))),
        h('tr', null, h('td', null, 'Far-land grids'), h('td', null, yes(x.has_far))),
        h('tr', null, h('td', null, 'Heights above'), h('td', null, x.datum)),
        h('tr', null, h('td', null, 'Licence'), h('td', null, x.licence)),
        h('tr', null, h('td', null, 'Credit'), h('td', null, x.credits)),
        x.notes.length ? h('tr', null, h('td', null, 'Missing'), h('td', { class: 'wz-warn' }, x.notes.join('; '))) : null))),
    s.others.length ? h('p', { class: 'wz-muted' }, `Not here: ${s.others.map((o) => `${o.id} (${o.region})`).join(', ')}.`) : null,
    chosen ? optionsForm(chosen) : null,
    h('div', { class: 'wz-actions' }, h('button', { onclick: () => go('lap') }, 'Back: the lap'), h('span', { class: 'spacer' }), next('Next: the recipe', 'recipe', !!(chosen && reachable().recipe))),
  );
  go2nav();
}

const FAR_DEFAULTS = { far: true, far_km: 12, far_arable: 0.5, far_field: 300 };

function chooseSource(x, user) {
  if (S.terrain === x.id && S.opts) return;
  S.terrain = x.id;
  S.opts = { ...x.defaults, width: x.defaults.width ?? '', despike: false, grid_offset: 5, ...FAR_DEFAULTS };
  if (user) M.check = null;
  save();
}

function optionsForm(x) {
  const o = S.opts;
  const set = (k, v, redraw = true) => { o[k] = v; M.check = null; save(); if (redraw) sourcesPage(); };
  return [
    h('h2', null, 'What the build measures'),
    h('p', { class: 'wz-muted' }, 'Defaults by source: the photo (and the kerbs and run-off in it) where the source has one, the intensity in England, measured barriers where there is a surface model.'),
    h('div', { class: 'wz-form' },
      h('label', null, 'Asphalt edges'), h('select', { onchange: (e) => { o.photo = e.target.value === 'photo'; o.intensity = e.target.value === 'intensity'; if (!o.photo) { o.kerbs = 'curvature'; o.runoff_zones = 'recipe'; } set('width', o.photo || o.intensity ? '' : (o.width || 12)); } },
        h('option', { value: 'photo', disabled: !x.has_photo, selected: o.photo }, 'aerial photo'),
        h('option', { value: 'intensity', disabled: !x.has_intensity, selected: o.intensity }, 'LiDAR intensity'),
        h('option', { value: 'grass', selected: !o.photo && !o.intensity }, 'mapped grass (and a typical width)')),
      h('label', null, 'Kerbs'), h('select', { onchange: (e) => set('kerbs', e.target.value) },
        h('option', { value: 'photo', disabled: !o.photo, selected: o.kerbs === 'photo' }, 'measured in the photo'),
        h('option', { value: 'curvature', selected: o.kerbs !== 'photo' }, 'by curvature (the sim\'s rule)')),
      h('label', null, 'Run-off'), h('select', { onchange: (e) => set('runoff_zones', e.target.value) },
        h('option', { value: 'photo', disabled: !(o.photo && o.kerbs === 'photo'), selected: o.runoff_zones === 'photo' }, 'measured in the photo'),
        h('option', { value: 'recipe', selected: o.runoff_zones !== 'photo' }, 'by hand later ([[runoff]])')),
      h('label', null, 'Barriers'), h('select', { onchange: (e) => set('barriers', e.target.value) },
        h('option', { value: 'measured', disabled: !x.has_dsm, selected: o.barriers === 'measured' }, 'mapped and measured'),
        h('option', { value: 'mapped', selected: o.barriers !== 'measured' }, 'mapped only')),
      h('label', null, 'Typical width'), h('input', { type: 'number', step: '0.5', value: o.width, placeholder: 'm', oninput: (e) => set('width', e.target.value, false) }),
      h('span', { class: 'hint' }, "Only for edges from the mapped grass: the asphalt's typical width where too little grass is mapped."),
      h('label', null, 'Grid offset'), h('input', { type: 'number', step: '0.5', value: o.grid_offset, oninput: (e) => set('grid_offset', e.target.value, false) }),
      h('span', { class: 'hint' }, 'The pole car\'s distance behind the start line [m]; check it on the photo.'),
      h('label', null, 'Tunnel under the lap'), h('label', null, h('input', { type: 'checkbox', checked: !!o.despike, onchange: (e) => set('despike', e.target.checked) }), 'bridge dips in the heights (despike)')),
    h('h2', null, 'The far land'),
    h('p', { class: 'wz-muted' }, x.far_glo30
      ? 'Kilometres of terrain round the circuit for the horizon: Copernicus GLO-30 (30 m, read by HTTP Range and resampled to 10 m), OpenStreetMap\'s land use, woods, buildings and roads over it. Fetch downloads it with the rest.'
      : 'Kilometres of terrain round the circuit for the horizon: the source\'s own ground and surface scaled down to 10 m, OpenStreetMap\'s land use, buildings and roads over it. Fetch downloads it with the rest.'),
    h('div', { class: 'wz-form' },
      h('label', null, 'Far land'), h('label', null, h('input', { type: 'checkbox', checked: o.far !== false, onchange: (e) => set('far', e.target.checked) }), 'build it ([far] in the recipe)'),
      o.far !== false ? [
        h('label', null, 'Square'), h('input', { type: 'number', step: '1', min: 4, max: 20, value: o.far_km ?? FAR_DEFAULTS.far_km, oninput: (e) => set('far_km', e.target.value, false) }),
        h('span', { class: 'hint' }, 'its side [km], centred on the start line (placed by hand) or the circuit'),
        h('label', null, 'Unmapped fields'), h('input', { type: 'number', step: '0.05', min: 0, max: 1, value: o.far_arable ?? FAR_DEFAULTS.far_arable, oninput: (e) => set('far_arable', e.target.value, false) }),
        h('span', { class: 'hint' }, 'the share of the land OpenStreetMap leaves unmapped that is under crops (the rest grass), from the region\'s farming'),
        h('label', null, 'Field width'), h('input', { type: 'number', step: '10', min: 20, value: o.far_field ?? FAR_DEFAULTS.far_field, oninput: (e) => set('far_field', e.target.value, false) }),
        h('span', { class: 'hint' }, 'their typical width [m]'),
      ] : null),
  ];
}

function startPoint(r) {
  if (r.start) return r.start;
  const n = M.raceways && (M.raceways.nodes || []).find((x) => x.id === r.start_node);
  return n ? [n.lat, n.lon] : null;
}

function recipeBody(dryRun) {
  const st = lapState();
  const r = st.recipe;
  const route = st.route || { points: [], length: 0, names: '' };
  const o = S.opts || {};
  const num = (v) => (v === '' || v == null || !Number.isFinite(Number(v)) ? undefined : Number(v));
  const pit = S.pit.mode === 'none' ? { none: true } : num(S.pit.width) ? { width: num(S.pit.width) } : undefined;
  return {
    id: S.id, name: S.name, venue: S.venue || undefined, layout: S.layout, country: S.country,
    bbox: L.bboxAround(route.points, 150), terrain: S.terrain,
    ways: r.ways, start_node: r.start_node, hint: r.hint, start: r.start,
    photo: !!o.photo, intensity: !!o.intensity, kerbs: o.kerbs, runoff_zones: o.runoff_zones, barriers: o.barriers,
    pit_lane: pit, width: num(o.width), despike: !!o.despike, grid_offset: num(o.grid_offset),
    notes: S.notes || undefined, lap_names: route.names || undefined, lap_length: Math.round(route.length),
    expected_length: num(S.expectedKm) ? num(S.expectedKm) * 1000 : undefined,
    far: o.far === false ? undefined : { size_km: num(o.far_km), arable: num(o.far_arable), field: num(o.far_field), centre: startPoint(r) || undefined, replace: !!S.replaceFar },
    overwrite: !!S.overwrite, dry_run: dryRun,
  };
}

function recipePage() {
  if (!S.id) S.id = L.slug(S.name);
  const edited = (key, v) => { S[key] = v; M.check = null; M.err.recipe = null; save(); recipeLive(); scheduleCheck(); };
  const field = (label, key, attrs = {}) => [h('label', null, label), h('input', { type: 'text', value: S[key] ?? '', ...attrs, oninput: (e) => edited(key, e.target.value) })];
  page(
    h('h2', null, 'Recipe'),
    h('p', { id: 'wz-recipe-paths' }),
    h('div', { class: 'wz-form' },
      field('Id', 'id', { class: 'mono' }),
      h('span', { class: 'hint', id: 'wz-id-hint' }),
      field('Name', 'name'),
      field('Venue', 'venue'),
      h('span', { class: 'hint' }, 'the library\'s name (Brands Hatch); the layout beside it'),
      field('Layout', 'layout'),
      field('Country', 'country', { class: 'mono', maxlength: 2 }),
      h('label', null, 'Why'), h('textarea', { placeholder: 'What was chosen and why (goes into the recipe\'s comments)', oninput: (e) => edited('notes', e.target.value) }, S.notes)),
    h('div', { id: 'wz-recipe-live' }),
  );
  recipeLive();
  if (!recipeChecked() && L.validId(S.id) && !M.busy.recipe && !M.err.recipe) checkRecipe(false);
}

function staleBox() {
  return writtenStale() ? h('div', { class: 'wz-box warn' }, 'The choices changed since the recipe was written; this step reads the file as written. ',
    h('button', { class: 'link', onclick: () => go('recipe') }, 'Write it again')) : null;
}

function recipeKey() {
  return JSON.stringify({ ...recipeBody(true), overwrite: false });
}

function writtenStale() {
  if (!S.written || !S.written.key || S.written.id !== S.id) return false;
  const st = lapState();
  return !!(st && !st.recipe.error) && S.written.key !== recipeKey();
}

function recipeChecked() {
  return M.check && M.checkKey === recipeKey() ? M.check : null;
}

function recipeLive() {
  const live = el('wz-recipe-live');
  if (!live) return;
  const checked = recipeChecked();
  const idOk = L.validId(S.id);
  const id = idOk ? S.id : '<id>';
  el('wz-recipe-paths').textContent = `Written to data/tracks/import/${id}.toml; the track builds into data/tracks/${id}.toml, its raw inputs go to data/raw/${id}/.`;
  fill(el('wz-id-hint'), idOk ? 'lower case, digits and _' : h('span', { class: 'wz-fail' }, 'lower case letters, digits and _, starting with a letter'));
  fill(live,
    h('div', { class: 'wz-actions' },
      h('button', { disabled: !idOk || !!M.busy.recipe, onclick: () => checkRecipe(false) }, M.busy.recipe ? 'Checking…' : 'Check'),
      checked && checked.exists ? h('label', null, h('input', { type: 'checkbox', checked: !!S.overwrite, onchange: (e) => { S.overwrite = e.target.checked; save(); recipeLive(); } }), 'replace the wizard\'s recipe already there') : null,
      h('span', { class: 'spacer' }),
      h('button', { class: 'primary', disabled: !checked || checked.written || !idOk || !!M.busy.recipe || (checked.exists && !S.overwrite), onclick: () => checkRecipe(true) }, checked && checked.written ? 'Written' : 'Write recipe')),
    errBox('recipe'),
    checked && ((checked.kept && checked.kept.length) || S.replaceFar) ? h('div', { class: 'wz-box' },
      checked.kept && checked.kept.length ? `Kept from the recipe there (the form does not edit them): ${checked.kept.join(', ')}.` : 'Nothing kept from the recipe there.',
      checked.far_kept || S.replaceFar ? h('label', { style: { display: 'block', marginTop: '4px' } },
        h('input', { type: 'checkbox', checked: !!S.replaceFar, onchange: (e) => { S.replaceFar = e.target.checked; M.check = null; save(); recipeLive(); scheduleCheck(); } }),
        ' replace its [far] with the far land chosen here') : null) : null,
    S.written && S.written.id === S.id ? (writtenStale()
      ? h('div', { class: 'wz-box warn' }, `Changed since it was written to ${S.written.path} (${S.written.time}): fetch and build read the file, so tick "replace" and write it again.`)
      : h('div', { class: 'wz-box ok' }, `Written: ${S.written.path} (${S.written.time}). `, h('button', { class: 'link', onclick: () => go('fetch') }, 'Next: fetch the inputs'))) : null,
    checked ? [h('h2', null, checked.written ? `The recipe, as written to ${checked.path}` : checked.exists ? `The recipe (replaces ${checked.path})` : 'The recipe, as it will be written'), h('pre', { class: 'wz-toml' }, tomlView(checked.text))] : h('p', { class: 'wz-muted' }, 'Check shows the recipe before anything is written; the importer\'s own loader checks it.'),
  );
}

function scheduleCheck() {
  clearTimeout(M.timers.check);
  M.timers.check = setTimeout(() => {
    if (S.step === 'recipe' && L.validId(S.id) && !M.busy.recipe && !recipeChecked()) checkRecipe(false);
  }, 500);
}

function tomlView(text) {
  return text.split('\n').map((l) => (l.trimStart().startsWith('#') ? h('span', { class: 'c' }, `${l}\n`) : `${l}\n`));
}

async function checkRecipe(write) {
  M.busy.recipe = true; M.err.recipe = null;
  if (S.step === 'recipe') recipeLive();
  const bodyNow = recipeBody(!write);
  const key = recipeKey();
  try {
    const r = await wapi.recipe(bodyNow);
    if (write) {
      S.written = { id: r.id, path: r.path, time: new Date().toLocaleTimeString(), key };
      S.plan = null;
      S.overwrite = false;
      save();
    }
    M.check = r; M.checkKey = key;
  } catch (e) {
    M.err.recipe = e.message;
    M.check = null;
  }
  M.busy.recipe = false;
  if (S.step === 'recipe') {
    recipeLive();
    if (!write && M.checkKey !== recipeKey() && !M.err.recipe) scheduleCheck();
  }
  go2nav();
}

function fetchPage() {
  const id = S.written && S.written.id;
  const plan = S.plan;
  const job = S.jobs.fetch;
  const todo = plan ? plan.files.filter((f) => /^(download|replace)$/.test(f.action || '')) : [];
  if (!plan && id && !M.busy.plan && !M.err.plan) { loadPlan(id); return; }
  if (plan && job && job.status !== 'running' && job.finished && !(plan.at > job.finished) && !M.busy.plan && !M.err.plan) { loadPlan(id); return; }
  page(
    h('h2', null, `Fetch the inputs: ${S.written ? S.written.path : ''}`),
    h('p', null, 'First a dry run: track-editor fetch --dry-run lists each file, where it comes from and its estimated size, and downloads nothing. Fetch then downloads them into data/raw/', h('span', { class: 'mono' }, id || ''), '/ (git-ignored), after you confirm.'),
    h('div', { class: 'wz-actions' }, h('button', { disabled: !!M.busy.plan, onclick: () => loadPlan(id) }, M.busy.plan ? 'Running the dry run…' : plan ? 'Dry run again' : 'Show the plan (dry run)')),
    staleBox(),
    errBox('plan'),
    plan ? [
      plan.error ? h('div', { class: 'wz-box fail mono' }, plan.error) : null,
      h('table', { class: 'wz-table' },
        h('thead', null, h('tr', null, h('th', null, 'What'), h('th', null, 'File'), h('th', null, 'From'), h('th', { class: 'num' }, 'Size'), h('th', null, 'Action'))),
        h('tbody', null, plan.files.map((f) => h('tr', null,
          h('td', null, f.what, f.area ? h('div', { class: 'wz-muted' }, f.area) : null),
          h('td', { class: 'path' }, (f.path || '').replace(/\//g, '/​')),
          h('td', { class: 'url', title: f.query || '' }, hostOf(f.url)),
          h('td', { class: 'num' }, f.size || '–', f.cap ? h('div', { class: 'wz-muted' }, `stops past ${L.fmtBytes(f.cap)}`) : null),
          h('td', { class: /^(download|replace)$/.test(f.action) ? 'wz-warn' : 'wz-muted' }, f.action || '–')))),
        h('tfoot', null, h('tr', null, h('td', { colspan: 3 }, todo.length ? `${todo.length} to download` : 'Nothing to download: every file is on disk'), h('td', { class: 'num' }, todo.length ? `~${L.fmtBytes(plan.total_bytes)}` : '–'), h('td', null, '')))),
      plan.licences ? h('p', { class: 'wz-muted' }, `Licences: ${plan.licences}`) : null,
      plan.summary ? h('p', { class: 'mono' }, plan.summary) : null,
      h('details', null, h('summary', { class: 'wz-muted' }, 'The dry run\'s output'), h('pre', { class: 'log' }, [plan.command, ...plan.lines, ...plan.stderr].join('\n'))),
      h('div', { class: 'wz-actions' },
        h('button', { class: 'danger', disabled: !todo.length || (job && job.status === 'running'), onclick: () => confirmFetch(id, plan, todo) }, 'Fetch…'),
        h('span', { class: 'spacer' }),
        next('Next: build', 'build', yesNo(!todo.length || (job && job.status === 'ok')))),
    ] : null,
    job ? jobView('fetch', job) : null,
  );
}

function hostOf(url) {
  try { return new URL(url).host; } catch { return url || '–'; }
}

async function loadPlan(id) {
  M.busy.plan = true; M.err.plan = null; fetchPage();
  try {
    S.plan = { ...(await wapi.plan(id)), at: new Date().toISOString() };
    save();
  } catch (e) {
    M.err.plan = e.message;
  }
  M.busy.plan = false;
  if (S.step === 'fetch') fetchPage();
}

async function confirmFetch(id, plan, todo) {
  const hosts = L.hostsOf(todo);
  const ok = await modal('Download the inputs', h('div', null,
    h('p', null, `This downloads ${todo.length} file${todo.length > 1 ? 's' : ''}, about ${L.fmtBytes(plan.total_bytes)} in all (estimates), into data/raw/${id}/, from:`),
    h('table', { class: 'kv' }, hosts.map((x) => h('tr', null, h('td', { class: 'mono' }, x.host), h('td', { class: 'num mono' }, `${x.files} file${x.files > 1 ? 's' : ''}, ~${L.fmtBytes(x.bytes)}`)))),
    plan.licences ? h('p', { class: 'muted' }, plan.licences) : null,
    h('p', null, 'Files already on disk are kept. It runs track-editor fetch --yes.')),
  [{ label: 'Cancel', value: false }, { label: `Download ~${L.fmtBytes(plan.total_bytes)}`, value: true, class: 'danger' }]);
  if (!ok) return;
  try {
    const j = await wapi.fetch(id);
    S.jobs.fetch = brief(j); save();
    follow('fetch', j.id);
  } catch (e) {
    M.err.plan = e.message;
  }
  fetchPage();
}

function buildPage() {
  const id = S.written && S.written.id;
  const pv = S.jobs.preview, ap = S.jobs.apply;
  const running = [pv, ap].some((j) => j && j.status === 'running');
  page(
    h('h2', null, `Build ${id || ''}`),
    h('p', null, 'A preview build writes the track into out/track-editor/', h('span', { class: 'mono' }, id || ''), '/preview/ and leaves data/ alone; its checks and overlays show whether the lap, edges and heights came out right. Apply builds it into data/: its own new files and its library entry. Other tracks\' files are not touched.'),
    h('div', { class: 'wz-actions' },
      h('button', { class: 'primary', disabled: running, onclick: () => startBuild(id, 'preview') }, 'Preview build'),
      h('button', { class: 'danger', disabled: running, onclick: () => confirmApply(id) }, 'Apply…'),
      h('span', { class: 'spacer' }),
      h('button', { disabled: !(ap && ap.status === 'ok'), title: 'Reload the editor on the new track', onclick: () => openInEditor(id) }, 'Open in editor')),
    staleBox(),
    pitBox(id, pv),
    errBox('build'),
    pv ? jobView('preview', pv) : null,
    ap ? jobView('apply', ap) : null,
  );
}

function pitBox(id, pv) {
  if (!id || S.pitMapped !== 0 || S.pit.mode === 'none') return null;
  const known = M.pitDrawn && M.pitDrawn.id === id ? M.pitDrawn : null;
  if (!known) {
    M.pitDrawn = { id, drawn: null };
    api.edits(id)
      .then((r) => { M.pitDrawn = { id, drawn: !!(r && r.edits && r.edits.pit_lane && r.edits.pit_lane.points) }; })
      .catch(() => { M.pitDrawn = { id, drawn: false }; })
      .finally(() => { if (S.step === 'build') buildPage(); });
    return null;
  }
  if (known.drawn !== false) return null;
  const previewed = !!(pv && pv.status === 'ok');
  return h('div', { class: 'wz-box warn' },
    h('div', null, L.PIT_MISSING),
    h('div', { class: 'wz-row', style: { marginTop: '6px' } },
      h('button', { class: 'small', disabled: !previewed, title: previewed ? 'Open the preview in the editor with the Pit lane tool' : 'Build a preview first', onclick: () => drawPitLane(id) }, 'Draw the pit lane…'),
      h('span', { class: 'wz-muted' }, previewed ? 'then save the edits and build the preview again' : 'after a preview build')));
}

function drawPitLane(id) {
  close();
  location.hash = `track=${encodeURIComponent(id)}&build=preview&tool=pit`;
  location.reload();
}

async function startBuild(id, target) {
  M.err.build = null;
  try {
    const j = await api.build(id, target === 'apply' ? { target, confirm: true } : { target });
    S.jobs[target] = brief(j); save();
    follow(target, j.id);
  } catch (e) {
    M.err.build = e.status === 404 ? `${e.message} (the editor lists a new recipe within 2 s; try again)` : e.message;
  }
  if (S.step === 'build') buildPage();
}

async function confirmApply(id) {
  const ok = await modal('Apply the build', h('div', null,
    h('p', null, `This builds ${id} into data/: data/tracks/${id}.toml, .height, .scenery.toml and .ground, the far land (.far, .far.toml) when the recipe has one, and adds its entry to data/tracks/library.toml. Other tracks' files (Zandvoort's) are not touched.`),
    h('p', null, 'A new library entry has no robot_lap window yet: until drive lap 3 measures one and it is added, cargo test\'s per-track checks fail for it.')),
  [{ label: 'Cancel', value: false }, { label: 'Apply', value: true, class: 'danger' }]);
  if (ok) startBuild(id, 'apply');
}

function openInEditor(id) {
  close();
  location.hash = `track=${encodeURIComponent(id)}`;
  location.reload();
}

const DIAGNOSTICS = [
  ['overlay.png', 'overlay (LiDAR)'], ['photo.png', 'photo'], ['photo_closeups.png', 'close-ups'],
  ['profile.svg', 'profile'], ['scenery.png', 'scenery'], ['report.txt', 'report'],
];

const brief = (j) => ({ id: j.id, status: j.status, command: j.command, error: j.error || null, result: j.result || null, finished: j.finished || null });

const sameJob = (j) => !!(S.written && j && j.track === S.written.id);

const AFTER = { fetch: () => { if (S.written) loadPlan(S.written.id); } };

function follow(key, jid, then = AFTER[key]) {
  clearTimeout(M.timers[key]);
  M.timers[key] = 'pending';
  const tick = async () => {
    try {
      let j = await api.job(jid);
      if (!sameJob(j)) j = { ...S.jobs[key], status: 'failed', error: 'the server restarted: the job is gone (run it again)', log: [] };
      M.logs[key] = j.log || [];
      S.jobs[key] = brief(j); save();
      if (!root.hidden && (S.step === 'fetch' || S.step === 'build')) {
        const pre = document.querySelector(`pre[data-job="${key}"]`);
        if (pre && j.status === 'running') { pre.textContent = M.logs[key].join('\n'); pre.scrollTop = pre.scrollHeight; } else { go(S.step); }
      }
      if (j.status === 'running') M.timers[key] = setTimeout(tick, 700);
      else { go2nav(); if (then) then(); }
    } catch (e) {
      if (e.status === 404) {
        S.jobs[key] = { ...S.jobs[key], status: 'failed', error: 'the server restarted: the job is gone (run it again)' }; save();
        M.timers[key] = null;
        if (!root.hidden && (S.step === 'fetch' || S.step === 'build')) go(S.step);
        return;
      }
      M.timers[key] = setTimeout(tick, 2000);
    }
  };
  tick();
}

function jobView(key, j) {
  if (j.status === 'running' && !M.timers[key]) follow(key, j.id);
  else if (j.status !== 'running' && !M.logs[key] && !M.asked[key]) {
    M.asked[key] = true;
    api.job(j.id).then((full) => {
      if (!sameJob(full)) return;
      M.logs[key] = full.log || [];
      S.jobs[key] = brief(full); save();
      if (!root.hidden && (S.step === 'fetch' || S.step === 'build')) go(S.step);
    }).catch(() => {  });
  }
  const res = j.result;
  return h('div', { class: 'wz-box' },
    h('div', { class: 'wz-row' },
      h('b', null, { fetch: 'Fetch', preview: 'Preview build', apply: 'Apply' }[key]),
      h('span', { class: `mono ${j.status === 'ok' ? 'wz-ok' : j.status === 'failed' ? 'wz-fail' : 'wz-warn'}` }, j.status),
      h('span', { class: 'mono wz-muted' }, j.id)),
    h('div', { class: 'mono wz-muted', style: { fontSize: '11px', wordBreak: 'break-all' } }, j.command),
    j.error ? h('div', { class: 'wz-fail mono' }, j.error) : null,
    res && res.error ? h('div', { class: 'wz-fail mono' }, res.error) : null,
    res && res.length ? h('div', { class: 'summary-grid' },
      h('span', { class: 'k' }, 'Length'), h('span', { class: 'mono' }, `${res.length.toFixed(1)} m`),
      h('span', { class: 'k' }, 'Width'), h('span', { class: 'mono' }, res.width ? `${res.width[0].toFixed(1)}–${res.width[1].toFixed(1)} m` : '–'),
      h('span', { class: 'k' }, 'Checks'), h('span', null, (res.checks || []).map((c) => h('div', { class: c.status === 'ok' ? 'wz-ok' : c.status === 'warn' ? 'wz-warn' : 'wz-fail' }, `${c.status}: ${c.text}`))),
      key !== 'fetch' && S.written ? [h('span', { class: 'k' }, 'Look at'), h('span', { class: 'wz-links' }, DIAGNOSTICS.map(([file, label]) => h('a', {
        href: `/api/track/${encodeURIComponent(S.written.id)}/diagnostics/${file}?build=${key === 'apply' ? 'current' : 'preview'}`, target: '_blank', rel: 'noopener', title: file,
      }, label)))] : null) : null,
    h('pre', { class: 'log', 'data-job': key }, (M.logs[key] || []).join('\n') || (j.status === 'running' ? 'starting…' : '(the log went with the server\'s restart)')));
}

if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init);
else init();
