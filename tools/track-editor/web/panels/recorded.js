import { h, fill, num, signed } from '../dom.js';
import { stationAtS } from '../geometry.js';
import { clock, deltas, bestLap, speedRange, segmentsByBin, rampColour, BINS } from '../recorded-logic.js';

export function recordedPanel(app, el) {
  let files = null, error = null, loadedFor = null, busy = null;
  let chosen = app.store.get('recordedChosen', {});

  async function list() {
    if (!app.track) return;
    try {
      files = await app.api.recorded(app.track.id);
      error = null;
    } catch (e) {
      files = null;
      error = e.missing ? 'Recorded laps are not available on this server.' : e.message;
    }
  }

  async function open(name, force) {
    if (!app.track) return;
    const key = `${app.track.id}:${app.build}:${app.stamp[app.build]}:${name}`;
    if (!force && loadedFor === key) return;
    loadedFor = key;
    chosen[app.track.id] = name;
    app.store.set('recordedChosen', chosen);
    busy = `Checking ${name} against the ${app.build} build…`;
    draw();
    try {
      app.recorded = name ? await app.api.checkRecorded(app.track.id, name, app.build) : null;
      error = null;
    } catch (e) {
      app.recorded = null;
      error = `${name}: ${e.message}`;
    }
    busy = null;
    app.profiles.invalidate();
    app.requestRender();
    draw();
  }

  async function load() {
    if (!app.track) return;
    await list();
    const name = chosen[app.track.id];
    if (name && files && files.some((f) => f.name === name)) await open(name);
    else { app.recorded = null; draw(); }
  }

  async function upload(ev) {
    const file = ev.target.files && ev.target.files[0];
    if (!file || !app.track) return;
    const name = file.name.replace(/[^A-Za-z0-9._-]/g, '_');
    busy = `Saving ${name}…`;
    draw();
    try {
      files = await app.api.saveRecorded(app.track.id, name, await file.text());
      await open(name, true);
    } catch (e) {
      busy = null;
      error = `${name}: ${e.message}`;
      draw();
    }
  }

  function go(s) {
    const t = app.primary;
    if (!t) return;
    const i = stationAtS(t, s);
    const pad = 60;
    app.map.fit([t.x[i] - pad, t.y[i] - pad, t.x[i] + pad, t.y[i] + pad]);
    app.pinned = i;
    app.setCursorS(s, 'recorded');
    app.profiles.reveal(s);
    app.requestRender();
  }

  function lapTable(rec) {
    const best = bestLap(rec);
    const d = deltas(best, rec.robot);
    const head = h('tr', null, h('th', null, ''), h('th', { class: 'num' }, 'Lap'), ['S1', 'S2', 'S3'].map((s) => h('th', { class: 'num' }, s)), h('th', { class: 'num' }, 'Top km/h'));
    const rows = (rec.laps || []).map((l) => h('tr', null,
      h('td', null, l.best ? h('b', null, `Lap ${l.lap}`) : `Lap ${l.lap}`),
      h('td', { class: 'num mono' }, clock(l.time)),
      l.sectors.map((s) => h('td', { class: 'num mono' }, num(s, 3))),
      h('td', { class: 'num mono' }, num(l.top_kmh, 0))));
    const robot = rec.robot ? h('tr', null,
      h('td', null, `Robot lap ${rec.robot.lap}${rec.robot.valid ? '' : ' (invalid)'}`),
      h('td', { class: 'num mono' }, clock(rec.robot.time)),
      rec.robot.sectors.map((s) => h('td', { class: 'num mono' }, num(s, 3))),
      h('td', null, '')) : null;
    const delta = d ? h('tr', null,
      h('td', null, 'Best − robot'),
      h('td', { class: 'num mono' }, signed(d.lap, 3)),
      d.sectors.map((s) => h('td', { class: 'num mono' }, s == null ? '–' : signed(s, 3))),
      h('td', null, '')) : null;
    return h('table', { class: 'kv' }, h('thead', null, head), h('tbody', null, rows, robot, delta));
  }

  function draw() {
    if (!app.track) { fill(el); return; }
    const name = chosen[app.track.id];
    const picker = h('input', { type: 'file', accept: '.gpx,.csv', hidden: true, onchange: upload });
    const head = h('div', { class: 'toolrow' },
      h('span', { class: 'muted' }, `${app.build} build`),
      h('span', { class: 'spacer' }),
      picker,
      h('button', { class: 'small', title: 'A GPX, or a CSV with time, lat, lon and optional height and speed. Kept in out/track-editor/<id>/reference/', onclick: () => picker.click() }, 'Add a lap file…'),
      h('button', { class: 'small', onclick: () => { loadedFor = null; load(); } }, 'Refresh'));
    const listing = files && files.length ? h('div', { class: 'file-list' }, files.map((f) => h('button', {
      class: f.name === name ? 'on' : '',
      title: f.path,
      onclick: () => open(f.name, true),
    }, f.name, h('span', { class: 'muted' }, f.where === 'kept' ? '  data/' : '  out/')))) : h('p', { class: 'muted' }, files ? 'No recorded laps for this track yet. Add a GPX or CSV, or run trace-check TRACK FILE --save.' : '');
    const rec = app.recorded;
    const body = [];
    if (busy) body.push(h('p', { class: 'muted' }, busy));
    if (error) body.push(h('p', { class: 'error-box' }, error));
    if (rec && !busy) {
      body.push(h('p', { class: 'muted mono', style: { fontSize: '11px' } },
        `${rec.format} · ${rec.fixes} fixes · ${num(rec.duration, 1)} s at ${num(rec.rate_hz, 1)} Hz · ${rec.near} near the lap`));
      if (rec.laps.length) body.push(lapTable(rec));
      else body.push(h('p', { class: 'muted' }, 'No complete lap (start line to start line) in the file.'));
      if (!rec.robot) body.push(h('p', { class: 'muted' }, 'No robot lap on this build yet: Robot laps, then Refresh.'));
      const off = rec.off;
      body.push(h('h3', null, 'Off the asphalt'),
        h('p', null, `${num(100 * off.past_edge, 1)} % of ${off.judged} fixes past an edge, ${num(100 * off.past_1m, 1)} % more than 1 m past.`),
        off.worst ? h('p', { class: 'muted' }, h('a', { href: '#', onclick: (e) => { e.preventDefault(); go(off.worst.s); } },
          `furthest ${num(Math.abs(off.worst.beyond), 2)} m ${off.worst.beyond > 0 ? 'past' : 'inside'} the ${off.worst.side} edge at s ${num(off.worst.s, 0)}`)) : null,
        off.stretches.length ? h('div', { class: 'finding-list' }, off.stretches.map((s) => h('div', { class: 'finding-row', onclick: () => go(s.s) },
          h('span', { class: 'mono' }, `${num(s.from, 0)}–${num(s.to, 0)}`),
          h('span', { class: 'what' }, `up to ${num(s.worst, 2)} m past the ${s.side} edge`)))) : null);
      body.push(h('h3', null, 'Height'), rec.height
        ? h('p', null, `Recorded minus the built surface: ${signed(rec.height.datum, 2)} m on average (the recording's datum and antenna); after it rms ${num(rec.height.rms, 2)} m, worst `,
          h('a', { href: '#', onclick: (e) => { e.preventDefault(); go(rec.height.s); } }, `${signed(rec.height.worst, 2)} m at s ${num(rec.height.s, 0)}`), '. The profiles show it against the build.')
        : h('p', { class: 'muted' }, 'The file has no heights.'));
      const [lo, hi] = speedRange(rec.points.kmh);
      body.push(h('div', { class: 'toolrow' }, h('span', { class: 'muted' }, 'Speed on the map'),
        h('span', { class: 'mono' }, `${num(lo, 0)}`),
        h('span', { style: { display: 'inline-block', width: '120px', height: '8px', background: `linear-gradient(90deg, ${rampColour(0)}, ${rampColour(0.5)}, ${rampColour(1)})` } }),
        h('span', { class: 'mono' }, `${num(hi, 0)} km/h`)));
    }
    fill(el, head, listing, body);
  }

  app.on('geometry', () => { loadedFor = null; if (app.recorded || chosen[app.track?.id]) load(); });
  return {
    load,
    render() {
      if (!app.track) return draw();
      const key = `${app.track.id}:${app.build}:${app.stamp[app.build]}:${chosen[app.track.id]}`;
      if (files === null && !error) load();
      else if (chosen[app.track.id] && loadedFor !== key) open(chosen[app.track.id]);
      draw();
    },
  };
}

export function drawRecorded(ctx, map, rec, t) {
  if (!rec || !rec.points || !t || rec.build !== t.build) return;
  const p = rec.points;
  const range = speedRange(p.kmh);
  const bins = segmentsByBin(p, range);
  ctx.lineWidth = 2.5;
  ctx.lineCap = 'round';
  for (let b = 0; b < BINS; b++) {
    if (!bins[b].length) continue;
    ctx.beginPath();
    for (const i of bins[b]) {
      const [x0, y0] = map.toScreen(p.x[i - 1], p.y[i - 1]);
      const [x1, y1] = map.toScreen(p.x[i], p.y[i]);
      ctx.moveTo(x0, y0);
      ctx.lineTo(x1, y1);
    }
    ctx.strokeStyle = rampColour((b + 0.5) / BINS);
    ctx.stroke();
  }
  ctx.lineCap = 'butt';
}
