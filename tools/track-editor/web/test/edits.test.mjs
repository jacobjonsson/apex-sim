import test from 'node:test';
import assert from 'node:assert/strict';
import {
  normalize, toWire, fingerprint, ids, nextId, list, find, remove, add, handles, handlePoint, setHandlePoint,
  minPoints, problems, describe, History, mentionedIds, drawPitLane,
} from '../edits.js';

test('a pit lane drawn by hand replaces the line and keeps the note', () => {
  const old = { note: 'from the photo', width: 11, inner: [[0, 0], [1, 1]] };
  const drawn = drawPitLane(old, [[1, 2], [3, 4], [5, 6]], 9.5);
  assert.deepEqual(drawn, { note: 'from the photo', width: 9.5, points: [[1, 2], [3, 4], [5, 6]] });
  assert.deepEqual(drawPitLane(undefined, [[1, 2], [3, 4]], NaN), { points: [[1, 2], [3, 4]] });
  const e = normalize({ pit_lane: drawn });
  assert.deepEqual(problems(e), []);
  assert.equal(handles('pit_lane', e.pit_lane).length, 3);
});

function sample() {
  return normalize({
    start: { at: [97408.9, 489403.0] },
    centreline: [{ id: 'c1', enabled: true, points: [[1, 2], [3, 4]] }],
    edge: [{ id: 'e1', enabled: false, note: 'past the wall', side: 'left', points: [[0, 0], [1, 1]] }],
    kerb: [{ id: 'k1', enabled: true, action: 'set', side: 'right', from: [1, 2], to: [3, 4], width: 1.4, kind: 'flat' }],
    runoff: [{ id: 'r1', enabled: true, action: 'set', side: 'both', from: [1, 2], to: [3, 4], surface: 'gravel', depth: 25 }],
    barrier: [{ id: 'b1', enabled: true, action: 'delete', points: [[5, 6]] }],
    stand: [{ id: 's1', enabled: true, name: 'Tarzan', kind: 'block', height: 8, corners: [[0, 0], [1, 0], [1, 1]] }],
  });
}

test('normalize fills missing lists and enabled', () => {
  const e = normalize({ edge: [{ id: 'e1', side: 'left', points: [] }], start: null });
  assert.deepEqual(e.kerb, []);
  assert.equal(e.edge[0].enabled, true);
  assert.ok(!('start' in e));
});

test('ids are generated like Edits::next_id', () => {
  const e = sample();
  assert.deepEqual(ids(e), ['c1', 'e1', 'k1', 'r1', 'b1', 's1']);
  assert.equal(nextId(e, 'e'), 'e2');
  assert.equal(nextId(e, 'x'), 'x1');
  e.edge.push({ id: 'e3', enabled: true, side: 'right', points: [] });
  assert.equal(nextId(e, 'e'), 'e2');
  const k = add(e, 'kerb', { action: 'delete', side: 'left', from: [0, 0], to: [1, 1] });
  assert.equal(k.id, 'k2');
  assert.equal(e.kerb.length, 2);
});

test('find, list and remove by id', () => {
  const e = sample();
  assert.equal(list(e).length, 6);
  assert.equal(find(e, 'r1').kind, 'runoff');
  assert.equal(find(e, 'start').kind, 'start');
  assert.equal(find(e, 'nope'), null);
  assert.ok(remove(e, 'k1'));
  assert.ok(!remove(e, 'k1'));
  assert.ok(remove(e, 'start'));
  assert.equal(find(e, 'start'), null);
});

test('the wire form leaves out empty optional fields', () => {
  const e = sample();
  e.kerb[0].note = '';
  e.stand[0].roof = false;
  e.edge[0].note = 'kept';
  const w = toWire(e);
  assert.ok(!('note' in w.kerb[0]));
  assert.ok(!('roof' in w.stand[0]));
  assert.equal(w.edge[0].note, 'kept');
  assert.equal(w.edge[0].enabled, false);
  assert.ok(!('pit_lane' in w));
  assert.deepEqual(w.start, { at: [97408.9, 489403.0] });
  assert.ok(!('corner' in w));
  // Corner names and a kerb's replace pass through a save untouched.
  const c = normalize({ ...e, corner: [{ name: 'Adelaide', from: [1, 2], to: [3, 4], note: null }] });
  c.kerb[0].replace = 'whole';
  const wc = toWire(c);
  assert.deepEqual(wc.corner, [{ name: 'Adelaide', from: [1, 2], to: [3, 4] }]);
  assert.equal(wc.kerb[0].replace, 'whole');
});

test('handles reach every point and move them', () => {
  const e = sample();
  assert.equal(handles('kerb', e.kerb[0]).length, 2);
  assert.equal(handles('stand', e.stand[0]).length, 3);
  assert.equal(handles('start', e.start).length, 1);
  const h = handles('edge', e.edge[0])[1];
  setHandlePoint(e.edge[0], h, [9, 9]);
  assert.deepEqual(handlePoint(e.edge[0], h), [9, 9]);
  const f = handles('kerb', e.kerb[0])[0];
  setHandlePoint(e.kerb[0], f, [7, 7]);
  assert.deepEqual(e.kerb[0].from, [7, 7]);
  assert.equal(minPoints('barrier', e.barrier[0]), 1);
  assert.equal(minPoints('stand', e.stand[0]), 3);
});

test('problems mirror the server checks', () => {
  const e = sample();
  assert.deepEqual(problems(e), []);
  e.kerb[0].width = 9;
  e.runoff[0].depth = 0.5;
  e.edge[0].points.pop();
  e.stand.push({ id: 'c1', enabled: true, name: 'x', corners: [[0, 0], [1, 1], [2, 0]] });
  const p = problems(e).join('\n');
  assert.match(p, /k1: width 9/);
  assert.match(p, /r1: depth/);
  assert.match(p, /e1: needs two/);
  assert.match(p, /c1 is used twice/);
});

test('descriptions name side and s range', () => {
  const e = sample();
  const sOf = (p) => p[0] * 100;
  assert.equal(describe('kerb', e.kerb[0], sOf), 'set right, flat 1.4 m, s 100–300');
  assert.equal(describe('barrier', e.barrier[0], sOf), 'delete near s 500');
  assert.equal(describe('edge', e.edge[0], () => null), 'left, 2 pts, s ?–?');
});

test('history undoes and redoes snapshots', () => {
  const h = new History(3);
  let st = { a: 1 };
  h.record(st); st = { a: 2 };
  h.record(st); st = { a: 3 };
  assert.ok(h.canUndo());
  st = h.undo(st);
  assert.deepEqual(st, { a: 2 });
  st = h.undo(st);
  assert.deepEqual(st, { a: 1 });
  assert.equal(h.undo(st), null);
  st = h.redo(st);
  assert.deepEqual(st, { a: 2 });
  // A new change drops the redo branch.
  h.record(st); st = { a: 9 };
  assert.ok(!h.canRedo());
  // The limit keeps the newest.
  for (let k = 0; k < 10; k++) { h.record(st); st = { a: k }; }
  assert.equal(h.past.length, 3);
});

test('note text mentions known edit ids', () => {
  const e = sample();
  assert.deepEqual(mentionedIds('I moved e1 and added k1; see e1, k9 and the start', e), ['e1', 'k1']);
});

test('the fingerprint ignores key order (the server sorts its keys)', () => {
  const ours = normalize({ edge: [{ id: 'e1', side: 'left', points: [[1, 2], [3, 4]] }] });
  const server = { barrier: [], centreline: [], edge: [{ enabled: true, id: 'e1', points: [[1, 2], [3, 4]], side: 'left' }], kerb: [], runoff: [], stand: [] };
  assert.equal(fingerprint(ours), fingerprint(server));
  assert.notEqual(fingerprint(ours), fingerprint({ ...server, edge: [{ ...server.edge[0], side: 'right' }] }));
});

test('elevation edits: listed last, points keep their value when moved, checked and described (APE-424)', () => {
  const e = sample();
  const z = add(e, 'elevation', { what: 'height', mode: 'set', blend: 30, points: [[10, 20, 612.5], [30, 40, 614]] });
  assert.equal(z.id, 'z1');
  assert.deepEqual(ids(e).slice(-1), ['z1']);
  assert.deepEqual(handles('elevation', z).map((hd) => hd.index), [0, 1]);
  setHandlePoint(z, { key: 'points', index: 1 }, [31, 41]);
  assert.deepEqual(z.points[1], [31, 41, 614]);
  assert.equal(minPoints('elevation', z), 1);
  assert.deepEqual(problems(e), []);
  z.points[0][2] = 9000;
  assert.match(problems(e)[0], /elevation z1/);
  z.points[0][2] = 612.5;
  assert.equal(describe('elevation', z, () => 100), 'height set, 612.50, 614.00 m, s 100–100');
  assert.equal(describe('elevation', { what: 'bank', mode: 'shift', points: [[0, 0, 2]] }, () => 5), 'bank shift, +2.0°, s 5');
  // The wire form keeps them; no verge or source when unset.
  const wire = toWire(e);
  assert.deepEqual(wire.elevation[0], { id: 'z1', enabled: true, what: 'height', mode: 'set', blend: 30, points: [[10, 20, 612.5], [31, 41, 614]] });
});
