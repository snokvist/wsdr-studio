// SPDX-License-Identifier: GPL-2.0-only
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { newStation, stationEvent } from '../src/fleetdata';

test('a closed adapter keeps the bands it had', () => {
  const s = newStation(2, 1);
  stationEvent(s, { type: 'caps', slot: 2, open: true, chip: 'MT7922', bus: 0, port: 'pci', bands: ['2.4', '5', '6'] });
  stationEvent(s, { type: 'caps', slot: 2, open: false });
  assert.deepEqual([s.open, s.bands], [false, ['2.4', '5', '6']]);
  stationEvent(s, { type: 'caps', slot: 2, open: true, pid: 0xa81a, bus: 1, port: '1' }); // (another one there; a node of before caps had bands)
  assert.deepEqual(s.bands, ['5']);
});
