// SPDX-License-Identifier: GPL-2.0-only
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { newStation, stationEvent } from '../src/fleetdata';

test('a closed adapter keeps its bands and link', () => {
  const s = newStation(2, 1);
  stationEvent(s, { type: 'caps', slot: 2, open: true, chip: 'RTL8822C', superspeed: true, ship_us: 90, bands: ['2.4', '5', '6'] });
  stationEvent(s, { type: 'caps', slot: 2, open: false });
  assert.deepEqual([s.open, s.bands, s.cu, s.usb3, s.shipUs], [false, ['2.4', '5', '6'], true, true, 90]);
  stationEvent(s, { type: 'caps', slot: 2, open: true, pid: 0xa81a }); // (another one there; a node of before caps had bands)
  assert.deepEqual([s.bands, s.usb3], [['5'], false]);
});
