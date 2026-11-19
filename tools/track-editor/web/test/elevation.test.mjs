import test from 'node:test';
import assert from 'node:assert/strict';
import { prepareTrack, sOfGrid } from '../geometry.js';
import {
  slopes, fade, offsetAt, valueAt, applyEdit, edited, gridAtS, insertIndex, inOrder, roundValue, problems,
} from '../elevation.js';

/** A circular lap of radius R, anticlockwise, stations every metre; z rolling. */
function circle(R = 200, origin = [1000, 2000, 50]) {
  const length = 2 * Math.PI * R;
  const n = Math.floor(length);
  const st = { s: [], x: [], y: [], z: [], bank_deg: [], half_width: [], curvature: [], left_x: [], left_y: [] };
  for (let i = 0; i < n; i++) {
    const a = i / R;
    st.s.push(i);
    st.x.push(R * Math.sin(a));
    st.y.push(R - R * Math.cos(a));
    st.z.push(5 + Math.sin(i / 40));
    st.bank_deg.push(1);
    st.half_width.push(5);
    st.curvature.push(1 / R);
    st.left_x.push(-Math.sin(a));
    st.left_y.push(Math.cos(a));
  }
  return prepareTrack({ build: 'current', length, frame: { origin, epsg: 28992 }, stations: st });
}

test('the offset is monotone, flat at the ends and fades smoothly (as elevation.rs)', () => {
  const u = [0, 100, 250], d = [3, -1, 2];
  const m = slopes(u, d);
  assert.deepEqual([m[0], m[2]], [0, 0]);
  const f = (x) => offsetAt(u, d, m, 30, x);
  const h = 1e-4;
  for (const x of [-30, 0, 100, 250, 280]) {
    assert.ok(Math.abs(f(x - h) - f(x + h)) < 1e-6, `step at ${x}`);
    const a = (f(x) - f(x - h)) / h, b = (f(x + h) - f(x)) / h;
    assert.ok(Math.abs(a - b) < 1e-3, `slope jump at ${x}: ${a} ${b}`);
  }
  assert.equal(f(-30.1), 0);
  assert.equal(f(280.1), 0);
  for (let x = 0; x <= 250; x++) assert.ok(f(x) >= -1 - 1e-9 && f(x) <= 3 + 1e-9);
  assert.equal(fade(0), 1);
  assert.equal(fade(1), 0);
  assert.ok(Math.abs(fade(0.5) - 0.5) < 1e-12);
});

test('a set height passes through its values (in the datum) and leaves the rest', () => {
  const t = circle();
  const pts = [300, 450].map((s) => [...gridAtS(t, s), 0]);
  pts[0][2] = 58; pts[1][2] = 57.5;
  const e = { id: 'z1', what: 'height', mode: 'set', blend: 30, points: pts };
  const r = edited(t, [e]);
  const res = r.results.get('z1');
  assert.ok(res.ok, res.error);
  // Frame z: the datum's 50 off.
  assert.ok(Math.abs(valueAt(t, r.z, 300) - 8) < 0.01, `${valueAt(t, r.z, 300)}`);
  assert.ok(Math.abs(valueAt(t, r.z, 450) - 7.5) < 0.01);
  for (const s of [100, 260, 490, 900]) assert.ok(Math.abs(valueAt(t, r.z, s) - valueAt(t, t.z, s)) < 1e-9, `s ${s}`);
  assert.deepEqual(Array.from(r.bank), Array.from(t.bank_deg));
});

test('a bank shift across the start line, and points out of order refused', () => {
  const t = circle();
  const e = { id: 'z2', what: 'bank', mode: 'shift', blend: 20, points: [[...gridAtS(t, t.length - 40), 3], [...gridAtS(t, 30), 3]] };
  const r = edited(t, [e]);
  assert.ok(r.results.get('z2').ok);
  for (const s of [t.length - 40, 0, 10, 30]) assert.ok(Math.abs(valueAt(t, r.bank, s) - 4) < 0.02, `s ${s}: ${valueAt(t, r.bank, s)}`);
  assert.ok(Math.abs(valueAt(t, r.bank, 100) - 1) < 1e-9);
  const back = { ...e, points: [e.points[1], e.points[0]] };
  assert.ok(!applyEdit(t, back, Float64Array.from(t.bank_deg)).ok);
  // Disabled: nothing.
  assert.equal(edited(t, [{ ...e, enabled: false }]).results.size, 0);
});

test('points go in in driving order, and stay there when dragged', () => {
  const t = circle();
  const e = { what: 'height', mode: 'set', blend: 30, points: [[...gridAtS(t, 100), 0], [...gridAtS(t, 200), 0]] };
  assert.equal(insertIndex(t, e, 150), 1);
  assert.equal(insertIndex(t, e, 250), 2);
  assert.equal(insertIndex(t, e, 90), 0);
  const L = t.length;
  assert.ok(inOrder([100, 150, 200], L, 30));
  assert.ok(!inOrder([100, 201, 200], L, 30));
  assert.ok(!inOrder([100, 101, 200], L, 30));
  assert.ok(inOrder([L - 10, 5], L, 30));
  assert.ok(Math.abs(sOfGrid(t, gridAtS(t, 123.4)) - 123.4) < 0.05);
  assert.equal(roundValue('height', 1.23456), 1.235);
  assert.equal(roundValue('bank', 1.23456), 1.23);
});

test('problems mirror ElevationEdit::check', () => {
  const ok = { id: 'z1', what: 'height', mode: 'set', blend: 30, points: [[1, 2, 600]] };
  assert.deepEqual(problems(ok), []);
  assert.match(problems({ ...ok, points: [] })[0], /one or more/);
  assert.match(problems({ ...ok, what: 'bank', points: [[1, 2, 40]] })[0], /outside -35/);
  assert.match(problems({ ...ok, mode: 'shift', points: [[1, 2, 31]] })[0], /outside -30/);
  assert.match(problems({ ...ok, blend: 2 })[0], /blend/);
  assert.match(problems({ ...ok, verge: 500 })[0], /verge/);
  assert.match(problems({ ...ok, points: [[1, 2]] })[0], /numbers/);
});
