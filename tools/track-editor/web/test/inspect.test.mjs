import test from 'node:test';
import assert from 'node:assert/strict';
import {
  inStretch, stretchMiddle, filterFindings, countFindings, severityBand, findingNote,
  materialRuns, heightRange, surfaceAt, sampleAt, stepS,
} from '../inspect-logic.js';

const f = (id, kind, severity, s_from, s_to, side = null) => ({ id, kind, severity, s_from, s_to, side, at: [1, 2], value: 0.5, message: `${kind} here` });

test('stretches across the start line', () => {
  assert.equal(inStretch(5, 0, 10), true);
  assert.equal(inStretch(11, 0, 10), false);
  assert.equal(inStretch(4250, 4200, 20), true);
  assert.equal(inStretch(10, 4200, 20), true);
  assert.equal(inStretch(100, 4200, 20), false);
  assert.equal(stretchMiddle(100, 200, 4000), 150);
  assert.equal(stretchMiddle(3900, 100, 4000), 0);
  assert.equal(stretchMiddle(3950, 150, 4000), 50);
});

test('findings filtered by kind and severity, sorted by s', () => {
  const list = [f('f2', 'width_jump', 'warn', 300, 320), f('f1', 'kerb_width', 'info', 100, 120), f('f3', 'edge_past_barrier', 'fail', 300, 310, 'left')];
  assert.deepEqual(filterFindings(list).map((x) => x.id), ['f1', 'f3', 'f2']);
  assert.deepEqual(filterFindings(list, { minSeverity: 'warn' }).map((x) => x.id), ['f3', 'f2']);
  assert.deepEqual(filterFindings(list, { kinds: new Set(['kerb_width', 'width_jump']) }).map((x) => x.id), ['f1', 'f2']);
  assert.deepEqual(countFindings(list), { kinds: { width_jump: 1, kerb_width: 1, edge_past_barrier: 1 }, severity: { info: 1, warn: 1, fail: 1 } });
});

test('the profile band takes the worst severity per station', () => {
  const s = Float64Array.from({ length: 10 }, (_, i) => i * 10);
  const band = severityBand(s, 100, [f('a', 'x', 'info', 10, 40), f('b', 'y', 'fail', 30, 30), f('c', 'z', 'warn', 85, 5)]);
  assert.deepEqual([...band], [2, 1, 1, 3, 1, 0, 0, 0, 0, 2]);
});

test('a note from a finding', () => {
  const n = findingNote(f('f7', 'edge_past_barrier', 'fail', 3620.4, 3830.6, 'left'));
  assert.equal(n.title, 'edge past barrier at s 3620–3831 left');
  assert.match(n.text, /^edge past barrier at s 3620–3831 left\nedge_past_barrier here \(finding f7, fail, value 0\.5\)$/);
});

test('section helpers: material runs, heights, sampling, stepping', () => {
  assert.deepEqual(materialRuns(['verge', 'kerb', 'kerb', 'asphalt', 'asphalt', 'asphalt']), [
    { material: 'verge', from: 0, to: 0 }, { material: 'kerb', from: 1, to: 2 }, { material: 'asphalt', from: 3, to: 5 }]);
  const sec = { from: -1, step: 0.5, surface: [1, 1.2, 1.4, 1.6, 1.8], dtm: [0.9, null, 1.3, 1.5, 1.9], dsm: [1, 9, 1.5, 1.6, 2], barriers: [{ offset: 1, height: 1.1 }] };
  assert.equal(surfaceAt(sec, 0), 1.4);
  assert.ok(Math.abs(surfaceAt(sec, 0.25) - 1.5) < 1e-12);
  assert.equal(surfaceAt(sec, 2), null);
  assert.equal(sampleAt(sec, 0.3), 3);
  assert.equal(sampleAt(sec, -9), 0);
  // The tree in the DSM (9 m) is left out of the range; the barrier's top (2.9) is in.
  const [lo, hi] = heightRange(sec);
  assert.ok(lo < 0.9 && lo > 0.6 && hi > 2.9 && hi < 3.5, `${lo} ${hi}`);
  assert.deepEqual(heightRange({ surface: [], dtm: [] }, { minSpan: 2 }), [0, 2]);
  assert.equal(stepS(4256.5, 1, 4257), 0.5);
  assert.equal(stepS(0.5, -1, 4257), 4256.5);
});
