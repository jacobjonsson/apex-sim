// Inspect tab: the track build's summary, the station under the cursor (or
// the one clicked), and the map's legend.

import { h, fill, num, signed, C } from '../dom.js';
import { frameToGrid, radiusText } from '../geometry.js';

const KERB = ['none', 'raised', 'flat'];
const RUNOFF = ['grass', 'gravel', 'paved'];

export function inspectPanel(app, el) {
  let pending = false;
  const render = () => {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; draw(); });
  };

  const row = (k, v, cls = 'num') => h('tr', null, h('td', null, k), h('td', { class: `${cls} mono` }, v));

  function draw() {
    const t = app.primary;
    if (!t) { fill(el, h('p', { class: 'muted' }, 'No track loaded.')); return; }
    let wmin = Infinity, wmax = -Infinity;
    for (let i = 0; i < t.n; i++) { const w = 2 * t.half_width[i]; if (w < wmin) wmin = w; if (w > wmax) wmax = w; }
    const g = t.raw;
    const pinned = app.pinned != null && app.pinned < t.n;
    const i = pinned ? app.pinned : app.cursor ? app.cursor.i : null;
    const parts = [
      h('h2', null, `${g.name || app.track.name} · ${t.build} build`),
      h('table', { class: 'kv' },
        row('Length', `${num(t.length, 2)} m`),
        row('Stations', `${t.n}`),
        row('Width', `${num(wmin, 2)} – ${num(wmax, 2)} m`),
        row('Kerbs, run-off zones', `${(g.kerbs || []).length}, ${(g.runoff || []).length}`),
        row('Barriers, buildings, trees', `${(g.barriers || []).length}, ${(g.buildings || []).length}, ${(g.trees || []).length}`),
        row('Frame origin', t.hasFrame ? `E ${num(t.origin[0], 2)}  N ${num(t.origin[1], 2)}` : 'none'),
        row('Grid', g.frame ? `EPSG:${g.frame.epsg}` : '–'),
      ),
    ];
    parts.push(h('h2', null, i == null ? 'Station' : `Station ${i}${pinned ? ' (pinned)' : ''}`,
      pinned ? h('button', { class: 'small', style: { marginLeft: '8px' }, onclick: () => app.pinStation(null) }, 'Unpin') : null));
    if (i == null) {
      parts.push(h('p', { class: 'muted' }, 'Hover the map or the profiles; click the map to pin a station.'));
    } else {
      const [E, N] = frameToGrid(t.origin, t.x[i], t.y[i]);
      const kerb = (side) => {
        const code = t[`kerb_${side}`][i];
        return code ? `${KERB[code]}, ${num(t[`kerb_strip_${side}`][i], 2)} m` : `none (strip ${num(t[`kerb_strip_${side}`][i], 2)} m)`;
      };
      const run = (side) => {
        const code = t[`runoff_${side}`][i];
        return code ? `${RUNOFF[code]}, ${num(t[`runoff_${side}_depth`][i], 1)} m` : 'grass';
      };
      parts.push(h('table', { class: 'kv' },
        row('s', `${num(t.s[i], 2)} m`),
        row('Centre x, y', `${num(t.x[i], 2)}, ${num(t.y[i], 2)}`),
        row('Grid E, N', `${num(E, 2)}, ${num(N, 2)}`),
        row('z', `${num(t.z[i], 3)} m`),
        row('Half width', `${num(t.half_width[i], 2)} m (width ${num(2 * t.half_width[i], 2)})`),
        row('Bank', `${signed(t.bank_deg[i], 2)}°`),
        row('Curvature', `${signed(t.curvature[i] * 1000, 2)} /km`),
        row('Radius', radiusText(t.curvature[i])),
        row('Kerb left', kerb('left'), ''),
        row('Kerb right', kerb('right'), ''),
        row('Run-off left', run('left'), ''),
        row('Run-off right', run('right'), ''),
        row('Verge left, right', `${num(t.verge_left[i], 1)}, ${num(t.verge_right[i], 1)} m`),
      ));
      if (app.cursor && app.cursor.src === 'map' && app.cursor.offset != null && !pinned) {
        parts.push(h('p', { class: 'muted mono' }, `cursor offset ${signed(app.cursor.offset, 2)} m (left +)`));
      }
    }
    parts.push(h('h2', null, 'Legend'), legend());
    fill(el, parts);
  }

  function legend() {
    const sw = (c, box) => h('span', { class: `swatch${box ? ' box' : ''}`, style: { background: c } });
    const item = (c, text, box) => [h('span', null, Array.isArray(c) ? c.map((x) => sw(x, box)) : sw(c, box)), h('span', null, text)];
    return h('div', { class: 'legend' },
      item(C.left, 'Left asphalt edge (in the direction of travel)'),
      item(C.right, 'Right asphalt edge'),
      item(C.raised, 'Raised kerb', true),
      item(C.flat, 'Flat kerb', true),
      item(C.gravel, 'Gravel run-off', true),
      item(C.paved, 'Paved run-off', true),
      item(C.pit, 'Pit lane'),
      item([C.barrier.wall, C.barrier.guard_rail, C.barrier.tyre_wall], 'Wall, guard rail, tyre wall'),
      item([C.barrier.catch_fence, C.barrier.fence], 'Catch fence, fence (dashed)'),
      item([C.building, C.grandstand], 'Building, grandstand', true),
      item([C.start, C.sector], 'Start line, sector line'),
      item([C.note.open, C.note.answered, C.note.resolved], 'Note: open, answered, resolved', true),
      item(C.del, 'Edit that deletes'),
    );
  }

  return { render };
}
