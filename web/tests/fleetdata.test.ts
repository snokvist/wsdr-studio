// SPDX-License-Identifier: GPL-2.0-only
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { newPass, newStation, stationEvent, trackPass } from '../src/fleetdata';
import type { Row } from '../src/protocol';

test('a closed adapter keeps its bands and link', () => {
  const s = newStation(2, 1);
  stationEvent(s, { type: 'caps', slot: 2, open: true, chip: 'RTL8822C', superspeed: true, ship_us: 90, bands: ['2.4', '5', '6'] });
  stationEvent(s, { type: 'caps', slot: 2, open: false });
  assert.deepEqual([s.open, s.bands, s.cu, s.usb3, s.shipUs], [false, ['2.4', '5', '6'], true, true, 90]);
  stationEvent(s, { type: 'caps', slot: 2, open: true, pid: 0xa81a }); // (another one there; a node of before caps had bands)
  assert.deepEqual([s.bands, s.usb3], [['5'], false]);
});

test('how long a sweep takes to come back', () => {
  const row = (mhz: number, step = -1, pass = 0) => ({ f0: (mhz - 20) * 1e6, df: 40e6 / 1024, bins: 1024, step, pass }) as Row;
  const p = newPass();
  let now = 1000;
  const stay = (mhz: number, ms: number) => { for (const end = now + ms; now < end; now += 50) trackPass(p, row(mhz), now); };
  stay(5500, 20_000);
  assert.equal(p.revisit, 0); // one frequency: no sweep
  for (const mhz of [5505, 5510, 5505, 5500, 5495, 5500]) stay(mhz, 500);
  assert.equal(p.revisit, 0); // tuned up, back and down by hand
  stay(5500, 6000);
  for (const mhz of [5200, 5240, 5280]) stay(mhz, 2500);
  assert.equal(p.revisit, 0); // (the first pass)
  for (const mhz of [5200, 5240, 5280, 5200]) stay(mhz, 2500);
  assert.equal(p.revisit, 7500);
  stay(5200, 6000);
  assert.equal(p.revisit, 0); // it stays there: the sweep has ended
  for (const mhz of [5240, 5280, 5240, 5280]) stay(mhz, 1000);
  assert.equal(p.revisit, 2000);
  now += 60_000;
  stay(5240, 50);
  assert.equal(p.revisit, 0); // stopped, and started again later
  for (const mhz of [5280, 5240, 5280]) stay(mhz, 1000);
  assert.equal(p.revisit, 2000);
  stay(5285, 1000);
  assert.equal(p.revisit, 0); // tuned on by hand
  for (const i of [0, 1, 2, 3, 5, 6, 7, 8]) trackPass(p, row(5200 + 40 * (i % 3), i % 3, Math.floor(i / 3)), now + 8000 * i); // the server's: long steps, a row lost
  assert.equal(p.revisit, 24_000);
  trackPass(p, row(5200), now + 80_000);
  assert.equal(p.revisit, 0);
});
