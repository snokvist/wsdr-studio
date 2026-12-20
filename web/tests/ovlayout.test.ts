// SPDX-License-Identifier: GPL-2.0-only
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { layoutOf, takePlaces, type Box } from '../src/ovlayout.ts';

test('layoutOf: whole px, inside the page, nothing on top of another, from 1280x700 up', () => {
  for (const [w, h] of [[1280, 700], [1280, 800], [1366, 768], [1440, 900], [1600, 900], [1920, 993], [1920, 1080]]) {
    const l = layoutOf(w, h);
    const boxes = Object.entries(l).flatMap(([k, v]): [string, Box][] => (typeof v === 'number' ? [] : Array.isArray(v) ? v.map((b, i) => [`${k} ${i}`, b]) : [[k, v]]));
    for (const [k, b] of boxes) {
      assert.ok([b.x, b.y, b.w, b.h].every(Number.isInteger), `${w}x${h} ${k}: whole px`);
      assert.ok(b.x >= 0 && b.y >= 0 && b.w > 0 && b.h > 0 && b.x + b.w <= w && b.y + b.h <= h, `${w}x${h} ${k}: inside`);
    }
    boxes.forEach(([k, a], i) => boxes.slice(i + 1).forEach(([m, b]) =>
      assert.ok(a.x + a.w <= b.x || b.x + b.w <= a.x || a.y + a.h <= b.y || b.y + b.h <= a.y, `${w}x${h}: ${k} on ${m}`)));
  }
});

test('layoutOf: a larger window is laid out as 1920x1080, a smaller one as 1280x700', () => {
  assert.deepEqual(layoutOf(3840, 2160), layoutOf(1920, 1080));
  assert.deepEqual(layoutOf(800, 600), layoutOf(1280, 700));
});

test('takePlaces: each keeps its place, a new one takes the first free, the rest wait', () => {
  let p = takePlaces([null, null, null], [4, 7]);
  assert.deepEqual(p, [4, 7, null]);
  p = takePlaces(p, [2, 7]);
  assert.deepEqual(p, [2, 7, null]);
  p = takePlaces(p, [1, 2, 7, 9]);
  assert.deepEqual(p, [2, 7, 1]); // (9 waits)
  assert.deepEqual(takePlaces(p, [1, 2, 9]), [2, 9, 1]);
});
