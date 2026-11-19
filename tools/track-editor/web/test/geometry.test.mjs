import test from 'node:test';
import assert from 'node:assert/strict';
import {
  prepareTrack, locate, stationAtS, sOfGrid, stretch, wrapS, deltaS, frameToGrid, gridToFrame,
  simplify, lodTolerance, tileLevel, tileSize, tilesFor, widthDifference, runs, PointIndex,
  polylineDistance, pointInPolygon, radiusText,
} from '../geometry.js';

/** A circular lap of radius R, anticlockwise (a left-hander), stations every metre. */
function circle(R = 100, origin = [1000, 2000, 0], hw = 5) {
  const length = 2 * Math.PI * R;
  const n = Math.floor(length);
  const st = { s: [], x: [], y: [], z: [], bank_deg: [], half_width: [], curvature: [], left_x: [], left_y: [] };
  for (let i = 0; i < n; i++) {
    const a = i / R;
    st.s.push(i);
    st.x.push(R * Math.sin(a));
    st.y.push(R - R * Math.cos(a));
    st.z.push(0);
    st.bank_deg.push(0);
    st.half_width.push(hw);
    st.curvature.push(1 / R);
    // Travelling (cos a, sin a); left is (-sin a, cos a).
    st.left_x.push(-Math.sin(a));
    st.left_y.push(Math.cos(a));
  }
  st.kerb_left = st.s.map((s) => (s >= 10 && s <= 20 ? 1 : 0));
  st.kerb_strip_left = st.s.map(() => 1);
  st.kerb_strip_right = st.s.map(() => 1);
  return { build: 'current', length, frame: { origin, epsg: 28992 }, stations: st };
}

test('grid and frame convert both ways', () => {
  const o = [97408.947, 489403.048, -0.8];
  const g = frameToGrid(o, 10, -20);
  assert.deepEqual(g, [97418.947, 489383.048]);
  const f = gridToFrame(o, g);
  assert.ok(Math.abs(f[0] - 10) < 1e-9 && Math.abs(f[1] + 20) < 1e-9);
});

test('s wraps and differences take the short way round', () => {
  assert.equal(wrapS(-1, 100), 99);
  assert.equal(wrapS(250, 100), 50);
  assert.equal(deltaS(95, 5, 100), 10);
  assert.equal(deltaS(5, 95, 100), -10);
});

test('edges sit half the width either side', () => {
  const t = prepareTrack(circle());
  // Station 0 at (0, 0) heading east: left is north.
  assert.ok(Math.abs(t.ley[0] - 5) < 1e-9 && Math.abs(t.rey[0] + 5) < 1e-9);
  // Kerb strip of 1 m beyond the left edge.
  assert.ok(Math.abs(t.kly[0] - 6) < 1e-9);
});

test('a point is located by station, s and offset (left +)', () => {
  const t = prepareTrack(circle());
  // Inside the circle (left of an anticlockwise lap), near station 50.
  const a = 50 / 100;
  const r = 97;
  const l = locate(t, r * Math.sin(a), 100 - r * Math.cos(a));
  assert.equal(l.i, 50);
  assert.ok(Math.abs(l.offset - 3) < 1e-6, `${l.offset}`);
  assert.ok(Math.abs(l.s - 50) < 0.05, `${l.s}`);
  // Outside: right of the lap.
  const o = locate(t, 104 * Math.sin(a), 100 - 104 * Math.cos(a));
  assert.ok(Math.abs(o.offset + 4) < 1e-6);
});

test('the spatial index finds the same point as a scan', () => {
  const xs = [], ys = [];
  let seed = 7;
  const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);
  for (let i = 0; i < 2000; i++) { xs.push(rnd() * 1000 - 500); ys.push(rnd() * 600 - 300); }
  const idx = new PointIndex(Float64Array.from(xs), Float64Array.from(ys), 16);
  for (let k = 0; k < 200; k++) {
    const x = rnd() * 1600 - 800, y = rnd() * 1200 - 600;
    let best = -1, bd = Infinity;
    for (let i = 0; i < xs.length; i++) {
      const d = Math.hypot(xs[i] - x, ys[i] - y);
      if (d < bd) { bd = d; best = i; }
    }
    const r = idx.nearest(x, y);
    assert.ok(Math.abs(r.d - bd) < 1e-9, `query ${x},${y}: ${r.i} vs ${best}`);
  }
});

test('the spatial index answers a point far off its grid quickly (a point on another track grid)', () => {
  const xs = [], ys = [];
  for (let i = 0; i < 4000; i++) { xs.push(Math.cos(i / 637) * 500); ys.push(Math.sin(i / 637) * 300); }
  const idx = new PointIndex(Float64Array.from(xs), Float64Array.from(ys), 16);
  const t0 = Date.now();
  for (const [x, y] of [[-6.1e5, -4.7e6], [9.7e4, 4.9e5], [1e9, -1e9], [0, 2000]]) {
    let bd = Infinity;
    for (let i = 0; i < xs.length; i++) bd = Math.min(bd, Math.hypot(xs[i] - x, ys[i] - y));
    const r = idx.nearest(x, y);
    assert.ok(Math.abs(r.d - bd) <= 1e-6 * bd, `query ${x},${y}: ${r.d} vs ${bd}`);
  }
  assert.ok(Date.now() - t0 < 500, `${Date.now() - t0} ms`);
});

test('stations by s, s of grid points and stretches across the line', () => {
  const t = prepareTrack(circle());
  assert.equal(stationAtS(t, 10.4), 10);
  assert.equal(stationAtS(t, 10.6), 11);
  assert.equal(stationAtS(t, -0.2), 0);
  assert.equal(stationAtS(t, t.length - 0.1), 0);
  const g = frameToGrid(t.origin, t.x[200], t.y[200]);
  assert.ok(Math.abs(sOfGrid(t, g) - 200) < 1e-6);
  const st = stretch(t, t.length - 3, 2);
  assert.deepEqual(st, [t.n - 3, t.n - 2, t.n - 1, 0, 1, 2]);
  assert.deepEqual(stretch(t, 5, 8), [5, 6, 7, 8]);
});

test('simplification keeps corners and drops straight points', () => {
  const xs = [0, 1, 2, 3, 4, 4, 4, 4], ys = [0, 0, 0, 0, 0, 1, 2, 3];
  assert.deepEqual([...simplify(xs, ys, 0.1)], [0, 4, 7]);
  // A circle of 628 points at 0.5 m keeps few; at 1 mm keeps most.
  const t = prepareTrack(circle());
  const coarse = simplify(t.x, t.y, 0.5).length, fine = simplify(t.x, t.y, 0.001).length;
  assert.ok(coarse < 60 && fine > 300, `${coarse} ${fine}`);
  // Every dropped point stays within the tolerance of the kept line.
  const keep = simplify(t.x, t.y, 0.5);
  const pts = [...keep].map((i) => [t.x[i], t.y[i]]);
  for (let i = 0; i < t.n; i++) assert.ok(polylineDistance(pts, t.x[i], t.y[i]).d <= 0.5 + 1e-9);
});

test('level of detail and tile levels follow the scale', () => {
  assert.equal(lodTolerance(0.01), 0);
  assert.equal(lodTolerance(2), 1);
  assert.equal(lodTolerance(8), 4);
  assert.equal(tileLevel(1), 0);
  assert.equal(tileLevel(1.2), 0);
  assert.equal(tileLevel(1.3), 1);
  assert.equal(tileLevel(0.3), -2);
  assert.equal(tileLevel(1000), 4);
  assert.equal(tileLevel(1e-4), -6);
  assert.equal(tileSize(0), 256);
  assert.equal(tileSize(2), 64);
});

test('tiles cover a rectangle, northern rows first', () => {
  const t = tilesFor(0, -10, -10, 300, 10);
  assert.deepEqual(t, [{ x: -1, y: 0 }, { x: 0, y: 0 }, { x: 1, y: 0 }, { x: -1, y: -1 }, { x: 0, y: -1 }, { x: 1, y: -1 }]);
});

test('width difference compares stations at the same s', () => {
  const a = prepareTrack(circle(100, [0, 0, 0], 5));
  const b = prepareTrack(circle(100, [0, 0, 0], 6));
  const d = widthDifference(a, b);
  assert.equal(d.length, a.n);
  assert.ok(d.every((v) => Math.abs(v - 2) < 1e-9));
});

test('runs group equal codes', () => {
  assert.deepEqual(runs([0, 1, 1, 0, 2, 2, 2, 1]), [
    { from: 1, to: 2, code: 1 }, { from: 4, to: 6, code: 2 }, { from: 7, to: 7, code: 1 },
  ]);
});

test('polygons and radii', () => {
  const sq = [[0, 0], [10, 0], [10, 10], [0, 10]];
  assert.ok(pointInPolygon(sq, 5, 5));
  assert.ok(!pointInPolygon(sq, 15, 5));
  assert.equal(polylineDistance(sq, 5, -3, true).d, 3);
  assert.equal(radiusText(0.01), '100 m L');
  assert.equal(radiusText(-0.02), '50 m R');
  assert.equal(radiusText(0), 'straight');
});
