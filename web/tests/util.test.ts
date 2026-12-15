// SPDX-License-Identifier: GPL-2.0-only
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { dbStep, loadPrefs } from '../src/util';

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
