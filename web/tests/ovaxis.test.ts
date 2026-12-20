// SPDX-License-Identifier: GPL-2.0-only
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { BREAK, cellAt, coverage, gridFor, makeAxis, regrid, visible } from '../src/ovaxis.ts';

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

test('makeAxis: two ranges, 2.4 GHz at least a quarter, a break between', () => {
  const ax = makeAxis([[2400, 2490], [5080, 6165]]);
  const [p24, p5] = ax.parts;
  assert.ok(Math.abs(p5.x0 - p24.x1 - BREAK) < 1e-12);
  assert.ok(Math.abs(p24.x1 - p24.x0 - 0.25 * (1 - BREAK)) < 1e-12);
  const [q24, q5] = makeAxis([[2400, 2490], [5170, 5260]]).parts; // (a half of the MHz: a half of the width)
  assert.ok(Math.abs(q24.x1 - q24.x0 - (q5.x1 - q5.x0)) < 1e-12);
  assert.ok(Math.abs(ax.X(6165) - 1) < 1e-12);
  assert.equal(ax.fAt((p24.x1 + p5.x0) / 2), null); // (in the break)
  assert.equal(ax.X(3000), p5.x0); // (between them: the next part's start)
  assert.ok(Math.abs(ax.fAt(ax.X(5500.7))! - 5500.7) < 1e-6);
});

test('visible: the bands that are not hidden, as long as something is tuned to another', () => {
  const both: [number, number][] = [[2400, 2490], [5170, 5260], [5940, 6100]];
  assert.deepEqual(visible(both, ''), both);
  assert.deepEqual(visible(both, '2.4'), both.slice(1));
  assert.deepEqual(visible(both, '5'), both.slice(0, 1));
  assert.deepEqual(visible([[5170, 5260]], '5'), [[5170, 5260]]);
  assert.deepEqual(visible([[2400, 2450]], '2.4'), [[2400, 2450]]);
  assert.deepEqual(visible([], '5'), [[2400, 2490], [5080, 5925]]);
});

test('gridFor: as fine as fits, 2.4 GHz and the rest each by itself, no finer than a bin', () => {
  const cells = (r: [number, number][], bin: number, most: number) => gridFor(r, bin, most).parts.map((p) => p.cell);
  assert.deepEqual(cells([[5230, 5270]], 0.0098, 800), [1 / 16]);
  assert.deepEqual(cells([[5230, 5270]], 0.078, 800), [1 / 8]);
  assert.deepEqual(cells([[5150, 5850]], 0.0098, 800), [1]);
  assert.deepEqual(cells([[2400, 2490], [5150, 5850], [5940, 6000]], 0.0098, 1600), [1 / 16, 1 / 2, 1 / 2]);
  const g = gridFor([[2400, 2490], [5150, 5850]], 0.0098, 1600);
  assert.equal(g.n, 1440 + 1400);
  assert.deepEqual([cellAt(g, 2400), cellAt(g, 2489.99), cellAt(g, 2490), cellAt(g, 5150.6), cellAt(g, 5849.9), cellAt(g, 5850)], [0, 1439, -1, 1441, 2839, -1]);
  assert.deepEqual([g.f[1441], g.w[1441], g.f[1], g.w[1]], [5150.5, 0.5, 2400.0625, 0.0625]);
  assert.equal(gridFor([], 0, 800).n, 0);
});

test('regrid: to wider and finer cells: the highest of those covered, or their mean power', () => {
  const none = (n: number) => new Float32Array(n).fill(NaN), fine = gridFor([[5000, 5004]], 0.5, 8), mhz = gridFor([[4999, 5005]], 1, 6);
  const f = Float32Array.from([1, 2, NaN, 3, NaN, NaN, 5, 4]);
  const w = regrid(f, fine, mhz, none(6));
  assert.deepEqual([...w], [NaN, 2, 3, NaN, 5, NaN]);
  assert.deepEqual([...regrid(w, mhz, fine, none(8))], [2, 2, 3, 3, NaN, NaN, 5, 5]);
  const tone = Float32Array.from([-60, -100, NaN, -90, NaN, NaN, -80, -80]); // (half a MHz at -60: -63 over the MHz)
  assert.deepEqual([...regrid(tone, fine, mhz, none(6), true)].map(Math.round), [NaN, -63, -90, NaN, -80, NaN]);
  const two = gridFor([[2400, 2402], [5000, 5004]], 1, 4); // (a band more: what was heard stays in its own)
  assert.deepEqual([...regrid(f, fine, two, none(6))], [NaN, NaN, 2, 3, NaN, 5]);
});
