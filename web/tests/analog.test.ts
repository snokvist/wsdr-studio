// SPDX-License-Identifier: GPL-2.0-only
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { AnalogStore } from '../src/look/analog';
import type { OtherSignal, Row } from '../src/protocol';

const BINS = 400; // 0.1 MHz each
// a stay at `centre` from t on: a level over 8 MHz round the signal at f, -90 dB elsewhere
function stay(s: AnalogStore, t: number, centre: number, f = 0, db = -40, slot = 2, gain = 0, scale = '') {
  const avg = Float32Array.from({ length: BINS }, (_, i) => (Math.abs(centre - 20 + i / 10 - f) <= 5 ? db : -90));
  for (const at of [t, t + 0.1]) s.row({ slot, t: at, gen: 1, step: Math.round(centre), pass: Math.floor(t), bins: BINS, f0: (centre - 20) * 1e6, df: 1e5, avg, max: avg } as Row, gain, scale);
}
const mark = (t: number, mhz: number, lo = mhz - 10, hi = mhz + 10): OtherSignal => [t, mhz, 6, 'A', 1e4, null, null, null, 15.625, lo, hi];
const lit = (s: AnalogStore, now = 1000) => [...s.lit(now)].sort(([a], [b]) => a - b).map(([ch, weak]) => `${ch}${weak ? ' weak' : ''}`).join(' ');

test('video lights the channel nearest it (not its neighbours a few MHz off in other bands), until it has not been heard for 15 s', () => {
  const s = new AnalogStore();
  stay(s, 1, 5805, 5806);
  assert.equal(lit(s), '');
  s.add(2, [mark(1.2, 5806.2), [1.2, 5810, 2, 'N', 500]], 0);
  assert.equal(lit(s), '5806'); // R5, not A4 5805 or B5 5809
  assert.equal(lit(s, 15000), '');
  s.add(2, [mark(1.2, 5806.2)], 0);
  s.keep = 48;
  assert.equal(lit(s, 47000), '5806'); // (a slow scan)
});
test('two transmitters a few MHz apart light one channel between them (their signals overlap)', () => {
  const s = new AnalogStore();
  stay(s, 1, 5805, 5807);
  s.add(2, [mark(1.2, 5806.4), mark(1.25, 5809)], 0); // R5 and B5
  assert.equal(lit(s), '5809');
});
test('a signal cut by the span is left out: its frequency is wrong', () => {
  const s = new AnalogStore();
  stay(s, 1, 5830, 5814);
  s.add(2, [mark(1.01, 5814, 5804, 5834), mark(1.2, 5814.5, 5804, 5832)], 0); // (recorded: a transmitter at 5806)
  assert.equal(lit(s), '');
});
test('a mark before its step’s first row belongs to that step, not the one before', () => {
  const s = new AnalogStore();
  stay(s, 1, 5780);
  stay(s, 1.3, 5805, 5806);
  s.add(2, [mark(1.26, 5806)], 0);
  assert.equal(lit(s), '5806');
});
test('what is far weaker than the strongest, such as its copies, is lit as weak; levels compare with the gain taken off', () => {
  const s = new AnalogStore(), at = (t: number, c: number, f: number, db: number, slot = 2, gain = 0) => {
    stay(s, t, c, f, db, slot, gain);
    s.add(slot, [mark(t + 0.2, f)], 0);
  };
  at(1, 5805, 5806, -40);
  at(2, 5770, 5769, -47); // (an MT7921's copy)
  at(3, 5820, 5834.5, -65); // (a mirror image: on no channel)
  assert.equal(lit(s), '5769 weak 5806');
  at(4, 5880, 5880, -24, 3, 20);
  assert.equal(lit(s), '5769 weak 5806 5880');
  at(5, 5720, 5725, -10, 3, 20);
  assert.equal(lit(s), '5725 5769 weak 5806 weak 5880 weak');
});
test('levels that do not compare make nothing weak, nor does a level not known', () => {
  const s = new AnalogStore();
  stay(s, 1, 5880, 5880, -20, 2, 0, 'a');
  stay(s, 2, 5658, 5658, -45, 3, 0, 'b'); // (another kind of adapter)
  s.add(2, [mark(1.2, 5880)], 0);
  s.add(3, [mark(2.2, 5658)], 0);
  assert.equal(lit(s), '5658 5880');
  const avg = new Float32Array(BINS).fill(-90);
  s.row({ slot: 4, t: 3, gen: 1, step: 1, pass: 0, bins: BINS, f0: 5712e6, df: 1e5, avg, max: avg } as Row, 0, 'a'); // (a short step: no settled row)
  s.add(4, [mark(3.02, 5732)], 0);
  assert.equal(lit(s), '5658 5732 5880');
});
