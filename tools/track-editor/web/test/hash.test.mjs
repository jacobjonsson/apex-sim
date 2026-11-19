import test from 'node:test';
import assert from 'node:assert/strict';
import { parseHash, formatHash } from '../hash.js';

test('the hash round-trips the view', () => {
  const st = { track: 'zandvoort', build: 'preview', at: [97408.9, 489403.05], zoom: 1.5, tiles: { photo: 1, hillshade: 0.6 }, show: ['edges', 'kerbs'] };
  const h = formatHash(st);
  assert.equal(h, '#track=zandvoort&build=preview&at=97408.90,489403.05&zoom=1.50&tiles=photo:100,hillshade:60&show=edges,kerbs');
  const p = parseHash(h);
  assert.equal(p.track, 'zandvoort');
  assert.equal(p.build, 'preview');
  assert.deepEqual(p.at, [97408.9, 489403.05]);
  assert.equal(p.zoom, 1.5);
  assert.deepEqual(p.tiles, { photo: 1, hillshade: 0.6 });
  assert.deepEqual(p.show, ['edges', 'kerbs']);
});

test('bad or missing values are ignored', () => {
  const p = parseHash('#build=other&at=1,x&zoom=&foo=bar');
  assert.equal(p.build, undefined);
  assert.equal(p.at, undefined);
  assert.equal(p.zoom, undefined);
  assert.equal(p.extra.foo, 'bar');
  assert.deepEqual(parseHash(''), { extra: {} });
  assert.deepEqual(parseHash('#tiles=photo').tiles, { photo: 1 });
});
