import test from 'node:test';
import assert from 'node:assert/strict';
import {
  projection, metres, polylineLength, toggleWay, chainLap, candidateOrder, lapRecipe, nearestOnPolyline,
  distanceToPolyline, bboxAround, growBox, lengthCheck, slug, validId, fmtBytes, hostsOf, splitWays, piecesByWay, normalizeOrder,
} from '../wizard-logic.js';
import { readFileSync } from 'node:fs';

/**
 * A square lap of four ways round 0.001 deg (~111 m a side at the equator):
 * a (1 -> 2) east, b (2 -> 3) north, c (3 -> 4) west, d (4 -> 1) south; e
 * is b mapped the other way (3 -> 2), f a one-way link the wrong way, g a
 * pit lane off a.
 */
function square() {
  const P = { 1: [0, 0], 2: [0, 0.001], 3: [0.001, 0.001], 4: [0.001, 0], 5: [0.0005, 0.0005] };
  const way = (id, nodes, extra = {}) => ({ id, nodes, points: nodes.map((n) => P[n]), oneway: false, ...extra });
  const list = [way(10, [1, 2]), way(11, [2, 3]), way(12, [3, 4]), way(13, [4, 1]), way(14, [3, 2]), way(15, [3, 2], { oneway: true }), way(16, [1, 5])];
  return new Map(list.map((w) => [w.id, w]));
}

test('the projection is local metres and inverts', () => {
  const p = projection(52.39, 4.54);
  const [x, y] = p.toXY(52.40, 4.55);
  assert.ok(Math.abs(y - 1111.95) < 0.5, `${y}`);
  assert.ok(Math.abs(x - 1111.95 * Math.cos(52.39 * Math.PI / 180)) < 0.5, `${x}`);
  const [lat, lon] = p.toLatLon(x, y);
  assert.ok(Math.abs(lat - 52.40) < 1e-9 && Math.abs(lon - 4.55) < 1e-9);
  // The projection and the lap module's metres agree within 0.1 % over a km.
  assert.ok(Math.abs(Math.hypot(x, y) / metres([52.39, 4.54], [52.40, 4.55]) - 1) < 1e-3);
});

test('ways chain into a closed lap, in order, with its length', () => {
  const w = square();
  const lap = chainLap(w, [10, 11, 12, 13]);
  assert.equal(lap.chained, true);
  assert.equal(lap.closed, true);
  assert.equal(lap.reversed, 0);
  assert.deepEqual(lap.points, [[0, 0], [0, 0.001], [0.001, 0.001], [0.001, 0]]);
  assert.ok(Math.abs(lap.length - 4 * 111.195) < 0.1, `${lap.length}`);
  assert.deepEqual(lapRecipe(lap, w, { start: [0, 0.0005] }), { mode: 'ways', ways: [10, 11, 12, 13], start: [0, 0.0005] });
  assert.deepEqual(lapRecipe(lap, w, { startNode: 2 }), { mode: 'ways', ways: [10, 11, 12, 13], start_node: 2 });
  assert.match(lapRecipe(lap, w, {}).error, /start line/);
});

test('an open or broken chain says where', () => {
  const w = square();
  const open = chainLap(w, [10, 11, 12]);
  assert.equal(open.chained, true);
  assert.equal(open.closed, false);
  assert.match(lapRecipe(open, w, { start: [0, 0] }).error, /not closed/);
  const broken = chainLap(w, [10, 12, 11, 13]);
  assert.equal(broken.chained, false);
  assert.deepEqual(broken.breaks, [1, 2, 3]);
  assert.match(lapRecipe(broken, w, { start: [0, 0] }).error, /do not join/);
  const missing = chainLap(w, [10, 99]);
  assert.deepEqual(missing.missing, [99]);
  assert.equal(chainLap(w, []).chained, false);
});

test('a way mapped the other way is driven backwards, and the recipe takes a hint', () => {
  const w = square();
  const lap = chainLap(w, [10, 14, 12, 13]);
  assert.equal(lap.closed, true);
  assert.deepEqual(lap.legs.map((l) => l.reversed), [false, true, false, false]);
  assert.deepEqual(lap.points, [[0, 0], [0, 0.001], [0.001, 0.001], [0.001, 0]]);
  const r = lapRecipe(lap, w, { start: [0, 0.0005] });
  assert.equal(r.mode, 'hint');
  assert.equal(r.start_node, 1); // on way 10, driven forwards
  assert.deepEqual(r.hint, { via: ['10', '14', '12', '13'], avoid: [], pick: 'shortest' });
  assert.deepEqual(r.start, [0, 0.0005]);
  // The first way backwards too: it is turned to meet the second.
  const back = chainLap(w, [14, 10, 13, 12]);
  assert.equal(back.closed, true);
  assert.deepEqual(back.legs.map((l) => l.reversed), [false, true, true, true]);
  // A one-way way may not be driven backwards.
  const against = chainLap(w, [10, 15, 12, 13]);
  assert.deepEqual(against.against, [15]);
  assert.match(lapRecipe(against, w, { start: [0, 0] }).error, /one-way/);
});

test('a lap that is one closed way', () => {
  const ring = new Map([[1, { id: 1, nodes: [1, 2, 3, 1], points: [[0, 0], [0, 0.001], [0.001, 0], [0, 0]] }]]);
  const lap = chainLap(ring, [1]);
  assert.equal(lap.closed, true);
  assert.equal(lap.points.length, 3);
  assert.ok(Math.abs(lap.length - (111.195 * 2 + 111.195 * Math.SQRT2)) < 0.2, `${lap.length}`);
});

test('ways toggle in and out of the order; a candidate gives its order', () => {
  assert.deepEqual(toggleWay([1, 2], 3), [1, 2, 3]);
  assert.deepEqual(toggleWay([1, 2, 3], 2), [1, 3]);
  assert.deepEqual(candidateOrder({ ways: [{ id: 5, reversed: false }, { id: 6, reversed: true }] }), [5, 6]);
  assert.deepEqual(candidateOrder(null), []);
});

test('the start line snaps to the lap', () => {
  const sq = [[0, 0], [100, 0], [100, 100], [0, 100]];
  const r = nearestOnPolyline(sq, [50, -7]);
  assert.deepEqual(r.point, [50, 0]);
  assert.equal(r.d, 7);
  assert.equal(r.s, 50);
  // The closing side counts on a closed lap only.
  const c = nearestOnPolyline(sq, [-3, 50]);
  assert.deepEqual([c.i, c.d, c.s], [3, 3, 350]);
  assert.equal(nearestOnPolyline(sq, [-3, 50], false).d, Math.hypot(3, 50));
  assert.equal(distanceToPolyline([[0, 0], [10, 0]], [5, 4]), 4);
  assert.equal(polylineLength([[0, 0], [0, 0.001]]).toFixed(2), '111.20');
});

test('boxes, lengths, ids and sizes', () => {
  const b = bboxAround([[51.356, 0.256], [51.361, 0.266]], 150);
  assert.deepEqual(b, [51.3546, 0.2538, 51.3624, 0.2682]);
  assert.ok(b[0] < 51.356 && b[3] > 0.266);
  assert.equal(bboxAround([]), null);
  const g = growBox([51.35, 0.25, 51.36, 0.27], 300);
  assert.ok(g[0] < 51.35 && g[2] > 51.36 && g[1] < 0.25 && g[3] > 0.27);
  assert.equal(lengthCheck(3908, 3.916).ok, true);
  assert.equal(lengthCheck(1929, 3.916).ok, false);
  assert.equal(lengthCheck(3908, null), null);
  assert.equal(slug('Brands Hatch GP'), 'brands_hatch_gp');
  assert.equal(slug('Autódromo do Estoril'), 'autodromo_do_estoril');
  assert.equal(slug('24 Heures'), 't_24_heures');
  assert.ok(validId('brands_hatch_gp') && !validId('Brands') && !validId('2x') && !validId(''));
  assert.equal(fmtBytes(85.3e6), '85.3 MB');
  assert.equal(fmtBytes(146e3), '146 KB');
  assert.equal(fmtBytes(300), '1 KB');
  assert.equal(fmtBytes(0), '0 KB'); // a plan with nothing to download (APE-427)
  const hosts = hostsOf([
    { url: 'https://environment.data.gov.uk/a', action: 'download', bytes: 10 },
    { url: 'https://environment.data.gov.uk/b', action: 'replace', bytes: 5 },
    { url: 'https://overpass-api.de/api/interpreter', action: 'keep (already on disk)', bytes: 7 },
  ]);
  assert.deepEqual(hosts, [{ host: 'environment.data.gov.uk', files: 2, bytes: 15 }]);
});

test("Paul Ricard's F1 lap leaves the Mistral straight part-way and comes back", () => {
  const text = readFileSync(new URL('../../testdata/overpass_paul_ricard.json', import.meta.url), 'utf8');
  const ways = JSON.parse(text).elements.filter((e) => e.type === 'way').map((e) => ({
    id: e.id, role: 'raceway', oneway: (e.tags || {}).oneway === 'yes', nodes: e.nodes, points: e.geometry.map((g) => [g.lat, g.lon]),
  }));
  const pieces = splitWays(ways);
  const byWay = piecesByWay(pieces);
  const mistral = 686705519;
  assert.deepEqual(byWay.get(mistral).map((p) => p.key), [1, 2, 3, 4, 5].map((k) => `${mistral}/${k}`));
  const map = new Map(pieces.map((p) => [p.key, p]));
  const f1 = [686705499, 1209342415, 790806550, 790806552, 686705508, 686705513, 686705515, 686705517, 1209342418, mistral, 1568166487, 229454180, mistral, 229454179, 1282557464, 1282552677, 686700676, 686700678, 686700682, 686700685, 686700689, 686700844, 686705495, 686705498];
  const legs = f1.map((id, k) => (id !== mistral ? { id } : k < 12 ? { id, from: 2378307888, to: 2380513759 } : { id, from: 2380513739, to: 1710359723 }));
  const order = candidateOrder({ ways: legs }, byWay);
  assert.deepEqual(order.filter((k) => k.startsWith(String(mistral))), [`${mistral}/1`, `${mistral}/5`]);
  const lap = chainLap(map, order);
  assert.equal(lap.closed, true, `${lap.breaks}`);
  assert.ok(Math.abs(lap.length / 5842 - 1) < 0.003, `${lap.length}`);
  assert.deepEqual(lapRecipe(lap, map, { startNode: 2255501646 }), { mode: 'ways', ways: f1, start_node: 2255501646 });
  const a1 = f1.filter((id, k) => id !== 1568166487 && id !== 229454180 && !(id === mistral && k > 11)).map((id) => ({ id }));
  const lapA = chainLap(map, candidateOrder({ ways: a1 }, byWay));
  assert.equal(lapA.closed, true);
  assert.ok(Math.abs(lapA.length - 5771) < 2, `${lapA.length}`);
  assert.deepEqual(normalizeOrder([mistral, '686705499/2', 686705513], pieces, byWay), [...byWay.get(mistral).map((p) => p.key), '686705499/2', '686705513']);
});
