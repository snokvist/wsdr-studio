// SPDX-License-Identifier: GPL-2.0-only
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { AnalogStore, copyDb } from '../src/look/analog';
import type { OtherSignal, Row } from '../src/protocol';

const BINS = 400; // 0.1 MHz each
// a stay at `centre` from t on: a level over 8 MHz round each signal, -90 dB elsewhere
function stay(s: AnalogStore, t: number, centre: number, signals: [number, number][], slot = 2, gain = 0, weaker = copyDb(false)) {
  const avg = Float32Array.from({ length: BINS }, (_, i) => signals.find(([f]) => Math.abs(centre - 20 + i / 10 - f) <= 5)?.[1] ?? -90);
  for (const at of [t, t + 0.1]) s.row({ slot, t: at, gen: 1, step: Math.round(centre), pass: Math.floor(t), bins: BINS, f0: (centre - 20) * 1e6, df: 1e5, avg, max: avg } as Row, gain, weaker);
}
const mark = (t: number, mhz: number, lo = mhz - 10, hi = mhz + 10, line = 15.625): OtherSignal => [t, mhz, 6, 'A', 1e4, null, null, null, line, lo, hi];
const found = (s: AnalogStore, now = 1000) => s.list(now).map((x) => [Math.round(x.mhz), x.copies.map(Math.round)]);

test('a transmitter is listed from its second mark on, and leaves a minute after its last', () => {
  const s = new AnalogStore();
  stay(s, 1, 5805, [[5806, -40]]);
  s.add(2, [mark(1.01, 5806.2)], 0);
  assert.deepEqual(found(s), []);
  s.add(2, [mark(1.2, 5805.9), [1.2, 5810, 2, 'N', 500]], 100);
  assert.deepEqual(found(s), [[5806, []]]);
  assert.equal(Math.round(s.list(5100)[0].age), 5);
  assert.equal(Math.round(s.list(5100)[0].db!), 50);
  assert.deepEqual(found(s, 61000), []);
});
test('a signal cut by the span is left out: its frequency is wrong', () => {
  const s = new AnalogStore();
  stay(s, 1, 5830, [[5814, -50]]);
  s.add(2, [mark(1.01, 5814, 5804, 5834), mark(1.2, 5814.5, 5804, 5832)], 0); // (recorded: a transmitter at 5806)
  assert.deepEqual(found(s), []);
});
test('a mark before its step’s first row belongs to that step, not the one before', () => {
  const s = new AnalogStore();
  stay(s, 1, 5780, []);
  stay(s, 1.3, 5805, [[5806, -40]]);
  s.add(2, [mark(1.26, 5806)], 0);
  s.add(2, [mark(1.35, 5806)], 0);
  assert.deepEqual(found(s), [[5806, []]]);
});
test('weaker copies 40 MHz off are named with their transmitter; less weak, or elsewhere, it is another', () => {
  const s = new AnalogStore(), at = (t: number, c: number, f: number, db: number, slot = 2, gain = 0) => {
    stay(s, t, c, [[f, db]], slot, gain);
    s.add(slot, [mark(t + 0.01, f), mark(t + 0.2, f)], 0);
  };
  at(1, 5805, 5806, -40);
  at(2, 5770, 5768, -60);
  at(3, 5845, 5846, -62);
  assert.deepEqual(found(s), [[5806, [5768, 5846]]]);
  at(4, 5880, 5880, -62); // (R7)
  assert.deepEqual(found(s), [[5806, [5768, 5846]], [5880, []]]);
  // the next Raceband channel, 12 dB down: another on an 8812BU, a copy on a MediaTek card (7 to 10 dB down there)
  for (const [mt, want] of [[false, [[5806, []], [5769, []]]], [true, [[5806, [5769]]]]] as const) {
    const u = new AnalogStore();
    for (const [i, [f, db]] of ([[5806, -40], [5769, -52]] as const).entries()) {
      stay(u, 1 + i, f, [[f, db]], 2, 0, copyDb(mt));
      u.add(2, [mark(1.01 + i, f), mark(1.2 + i, f)], 0);
    }
    assert.deepEqual(found(u), want);
  }
  const t = new AnalogStore();
  for (const [i, f] of [5769, 5806].entries()) {
    stay(t, 1 + i, f, [[f, -40 - 2 * i]]);
    t.add(2, [mark(1.01 + i, f), mark(1.2 + i, f)], 0);
  }
  assert.deepEqual(found(t), [[5769, []], [5806, []]]);
  // another adapter's levels compare with its gain taken off
  at(5, 5725, 5725, -10, 3, 20);
  assert.deepEqual(found(s)[0], [5725, []]);
});
