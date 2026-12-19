// SPDX-License-Identifier: GPL-2.0-only
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { BREAK, WIDE, coverage, gridFor, makeAxis, regrid, sameRanges } from '../src/ovaxis.ts';

test('coverage: per band, snapped out to 10 MHz, within the band', () => {
  assert.deepEqual(coverage([]), []);
  assert.deepEqual(coverage([[5150, 5490], [5470, 5850]]), [[5150, 5850]]);
  assert.deepEqual(coverage([[5153, 5847]]), [[5150, 5850]]);
  assert.deepEqual(coverage([[2401, 2489], [5080, 5900]]), [[2400, 2490], [5080, 5900]]);
  assert.deepEqual(coverage([[5170, 5895], [5945, 6425]]), [[5170, 5900], [5940, 6430]]); // (6 GHz: a part of its own)
  assert.deepEqual(coverage([[5900, 5940]]), [[5900, 5925], [5925, 5940]]); // (across the edge between them)
  assert.deepEqual(coverage([[5000, 5100]]), [[5080, 5100]]); // (below what the radio tunes: cut at the band's edge)
  assert.deepEqual(coverage([[3000, 4000]]), []); // (between the bands: nothing)
});

test('makeAxis: one range fills the width', () => {
  const ax = makeAxis([[5150, 5850]]);
  assert.equal(ax.X(5150), 0);
  assert.equal(ax.X(5850), 1);
  assert.equal(ax.X(5500), 0.5);
  assert.equal(ax.fAt(0.5), 5500);
  assert.equal(ax.X(5000), 0); // (out of it: the nearest end)
  assert.equal(ax.X(6000), 1);
});

test('makeAxis: two ranges, each MHz the same width, a break between', () => {
  const ax = makeAxis([[2400, 2490], [5080, 6165]]);
  const [p24, p5] = ax.parts;
  assert.ok(Math.abs(p5.x0 - p24.x1 - BREAK) < 1e-12);
  assert.ok(Math.abs((p24.x1 - p24.x0) / 90 - (p5.x1 - p5.x0) / 1085) < 1e-12);
  assert.ok(Math.abs(ax.X(6165) - 1) < 1e-12);
  assert.equal(ax.fAt((p24.x1 + p5.x0) / 2), null); // (in the break)
  assert.equal(ax.X(3000), p5.x0); // (between them: the next part's start)
  assert.equal(ax.fAt(1), 6164); // (the last cell)
  assert.equal(ax.fAt(ax.X(5500.7)), 5500); // (the cell it is in, not the nearest MHz)
});

test('makeAxis: nothing covered shows 5 GHz', () => {
  assert.deepEqual(makeAxis([]).parts.map((p) => [p.a, p.b]), [[5080, 5925]]);
});

test('sameRanges', () => {
  assert.ok(sameRanges([[1, 2]], [[1, 2]]));
  assert.ok(!sameRanges([[1, 2]], [[1, 3]]));
  assert.ok(!sameRanges([[1, 2]], []));
});

test('gridFor: finer cells over one narrow part, 1 MHz over more', () => {
  assert.deepEqual(gridFor([[5230, 5270]], 0.0098, 800), { lo: 5230, n: 640, cell: 1 / 16 });
  assert.deepEqual(gridFor([[5230, 5270]], 0.078, 800), { lo: 5230, n: 320, cell: 1 / 8 }); // (no finer than a bin)
  assert.deepEqual(gridFor([[5230, 5270]], 0.0098, 525), { lo: 5230, n: 320, cell: 1 / 8 }); // (a small window)
  assert.equal(gridFor([[5150, 5850]], 0.0098, 800), WIDE);
  assert.equal(gridFor([[5170, 5180], [5940, 5950]], 0.0049, 800), WIDE);
  assert.equal(gridFor([], 0, 800), WIDE);
});

test('regrid: to wider and finer cells: the highest of those covered, or their mean power', () => {
  const fine = { lo: 5000, n: 8, cell: 0.5 }, mhz = { lo: 4999, n: 6, cell: 1 };
  const f = Float32Array.from([1, 2, NaN, 3, NaN, NaN, 5, 4]);
  const w = regrid(f, fine, mhz, new Float32Array(6).fill(NaN));
  assert.deepEqual([...w], [NaN, 2, 3, NaN, 5, NaN]);
  assert.deepEqual([...regrid(w, mhz, fine, new Float32Array(8).fill(NaN))], [2, 2, 3, 3, NaN, NaN, 5, 5]);
  const tone = Float32Array.from([-60, -100, NaN, -90, NaN, NaN, -80, -80]); // (half a MHz at -60: -63 over the MHz)
  assert.deepEqual([...regrid(tone, fine, mhz, new Float32Array(6).fill(NaN), true)].map(Math.round), [NaN, -63, -90, NaN, -80, NaN]);
});

test('makeAxis: finer cells', () => {
  const ax = makeAxis([[5230, 5270]], 0.25);
  assert.equal(ax.cells.length, 160);
  assert.equal(ax.cells[1], 5230.25);
  assert.equal(ax.fAt(0.5), 5250);
  assert.equal(ax.fAt(1), 5269.75);
});
