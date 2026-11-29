import test from 'node:test';
import assert from 'node:assert/strict';
import { speedRange, rampColour, speedBin, segmentsByBin, clock, deltas, bestLap, profileRows, BINS } from '../recorded-logic.js';

test('the speed range drops the slowest and fastest 5 %', () => {
  const v = Array.from({ length: 101 }, (_, k) => k);
  assert.deepEqual(speedRange(v), [5, 95]);
  assert.deepEqual(speedRange([NaN, 50, 50]), [50, 51]);
  assert.deepEqual(speedRange([]), [0, 1]);
});

test('the ramp runs blue to amber to red and clamps', () => {
  assert.equal(rampColour(0), 'rgb(91, 127, 184)');
  assert.equal(rampColour(0.5), 'rgb(217, 170, 60)');
  assert.equal(rampColour(1), 'rgb(224, 106, 95)');
  assert.equal(rampColour(7), rampColour(1));
  assert.equal(rampColour(NaN), rampColour(0));
  assert.equal(speedBin(-10, [0, 100]), 0);
  assert.equal(speedBin(100, [0, 100]), BINS - 1);
  assert.equal(speedBin(50, [0, 100]), BINS / 2);
});

test('segments far from the lap are not drawn', () => {
  const p = { x: [0, 1, 2, 3], y: [0, 0, 0, 0], kmh: [0, 0, 100, 100], near: [true, true, false, true] };
  const bins = segmentsByBin(p, [0, 100]);
  assert.deepEqual(bins.flat(), [1]);
  assert.deepEqual(bins[0], [1]);
});

test('lap clock and deltas against the robot', () => {
  assert.equal(clock(121.41), '2:01.410');
  assert.equal(clock(59.5), '0:59.500');
  assert.equal(clock(NaN), '--:--.---');
  const rec = { laps: [{ lap: 1, time: 125, sectors: [40, 45, 40] }, { lap: 2, time: 120, sectors: [39, null, 41], best: true }] };
  const d = deltas(bestLap(rec), { time: 121, sectors: [40, 41, 40] });
  assert.equal(d.lap, -1);
  assert.deepEqual(d.sectors, [-1, null, 1]);
  assert.equal(deltas(null, { time: 1, sectors: [] }), null);
});

test('profile rows only for the build they were checked on, at its stations', () => {
  const t = { build: 'current', n: 3, z: Float64Array.from([1, 2, 3]) };
  const rec = { build: 'current', stations: { lap: 2, z: [1.1, 2.1, 3.1], kmh: [100, 120, 90] } };
  const rows = profileRows(rec, t);
  assert.deepEqual(rows.map((r) => r.key), ['rec_z', 'rec_v']);
  assert.equal(rows[0].base, t.z);
  assert.match(rows[0].label, /lap 2/);
  assert.deepEqual(profileRows({ ...rec, build: 'preview' }, t), []);
  assert.deepEqual(profileRows({ ...rec, stations: { z: [1, 2] } }, t), []);
  assert.deepEqual(profileRows(null, t), []);
});
