// SPDX-License-Identifier: GPL-2.0-only
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { dbStep, loadPrefs, ratesFor, searched, snap, tuneTop } from '../src/util';

test('dB label step: 5 or 10 dB with room, coarser on a short plot, never wider than the span', () => {
  assert.equal(dbStep(55, 400), 5);   // a tall plot: 5 dB
  assert.equal(dbStep(90, 400), 10);  // over 60 dB: 10 dB
  assert.equal(dbStep(55, 100), 10);  // the Fleet detail's short plot: 10 dB (5 dB stacked the labels)
  assert.equal(dbStep(90, 60), 50);   // very short: 50 dB
  assert.equal(dbStep(30, 20), 30);   // too short for any: the span, so both ends are labelled
});

test('preferences: the old "Mark signals" switch becomes Look for (on: All)', () => {
  const g = globalThis as { window?: unknown };
  for (const [stored, look] of [[{ wifiMarks: true }, 'all'], [{ wifiMarks: false }, 'off'], [{}, 'off'], [{ wifiMarks: true, look: 'elrs' }, 'elrs']] as const) {
    g.window = { wsdr: { prefs: { load: () => JSON.stringify(stored), save: () => {} } } }; // (the app's bridge: util.ts)
    const p = loadPrefs();
    assert.equal(p.look, look);
    assert.ok(!('wifiMarks' in p));
  }
  delete g.window;
});

test('the tuning grid ends at 6165 MHz, on the MT7922 at 6440 MHz', () => {
  assert.equal(snap(6300e6), 6165e6);
  for (const pid of [undefined, 0xb812, 0xc812, 0xa81a]) assert.equal(snap(6500e6, tuneTop(pid)), 6165e6);
  assert.equal(snap(6301e6, tuneTop(0x0616)), 6300e6);
  assert.equal(snap(6500e6, tuneTop(0x0616)), 6440e6);
  assert.equal(snap(5181e6, tuneTop(0x0616)), 5180e6); // below: the same grid
  assert.equal(snap(2480e6, tuneTop(0x0616)), 2484e6);
  assert.equal(snap(5900e6, tuneTop(0x7961)), 5900e6); // the MT7921: to 5945 MHz
  assert.equal(snap(5960e6, tuneTop(0x7961)), 5945e6);
});

test('spans searched: 20 and 40 MHz, for ELRS any, never a gapped one', () => {
  for (const fs of [20e6, 40e6]) assert.ok(searched('wifi', fs, false) && searched('elrs', fs, false) && !searched('elrs', fs, true));
  for (const fs of [2.5e6, 80e6]) assert.deepEqual([searched('elrs', fs, false), searched('all', fs, false)], [true, false]);
});

test('160 MHz, gapped, is offered for the MT7922 only', () => {
  const dev = (pid: number, max_msps: number, gapped_msps: number, min_msps = 0) =>
    ({ pid, model: '', chip: '', bus: 0, port: '', speed_mbps: 5000, controller: '', driver: '', can_open: true, max_msps, gapped_msps, min_msps });
  assert.deepEqual(ratesFor(dev(0x0616, 80, 160, 40), false).map((r) => [r.rate_sel, r.fs, r.gapped]), [[1, 40e6, false], [0, 80e6, false], [-1, 160e6, true]]);
  assert.equal(Math.max(...ratesFor(dev(0xb812, 40, 80), false).map((r) => r.fs)), 80e6);
  assert.equal(Math.max(...ratesFor(undefined, false).map((r) => r.fs)), 80e6);
});
