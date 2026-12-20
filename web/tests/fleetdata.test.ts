// SPDX-License-Identifier: GPL-2.0-only
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { canListen, earsOf, levelsCompare, newPass, newStation, stationEvent, trackPass, weakest } from '../src/fleetdata';
import type { Row } from '../src/protocol';

test('a closed adapter keeps its bands and link', () => {
  const s = newStation(2, 1);
  stationEvent(s, { type: 'caps', slot: 2, open: true, chip: 'RTL8822C', superspeed: true, ship_us: 90, bands: ['2.4', '5', '6'] });
  stationEvent(s, { type: 'caps', slot: 2, open: false });
  assert.deepEqual([s.open, s.bands, s.cu, s.usb3, s.shipUs], [false, ['2.4', '5', '6'], true, true, 90]);
  stationEvent(s, { type: 'caps', slot: 2, open: true, pid: 0xa81a }); // (another one there; a node of before caps had bands)
  assert.deepEqual([s.bands, s.usb3], [['5'], false]);
});

test("a node's light rows: as its settings say, unknown from an older node", () => {
  const s = newStation(16, 1);
  const dsp = { fft: 8192, rows_per_s: 25, paths: 'a', dc_remove: true };
  stationEvent(s, { type: 'settings', slot: 16, dsp });
  assert.equal(s.light, undefined);
  stationEvent(s, { type: 'settings', slot: 16, dsp: { ...dsp, light: true } }); // (no rx: no adapter open yet)
  assert.equal(s.light, true);
  stationEvent(s, { type: 'settings', slot: 16, dsp: { ...dsp, light: false }, rx: { gain_db: 20, agc: false, rate_sel: 1 } });
  assert.deepEqual([s.light, s.gainSet], [false, '20 dB']);
});

test('which adapters can be searched in the Fleet: those that receive 2.4 GHz', () => {
  const can = (caps: object) => { const s = newStation(16, 1); stationEvent(s, { type: 'caps', slot: 16, open: true, bands: ['2.4', '5'], ...caps }); return canListen(s); };
  assert.ok(can({}));
  assert.ok(!can({ bands: ['5'] }) && !can({ open: false }));
});

test('who listens for ELRS in the Fleet: those chosen, or the widest of each host', () => {
  const add = (slot: number, node: string, fs: number, bands = ['2.4', '5']) => {
    const s = newStation(slot, 1);
    stationEvent(s, { type: 'caps', slot, open: true, node, mac: `m${slot}`, bus: 1, bands, rates: [{ fs, gapped: false }] });
    return s;
  };
  const all = [add(16, 'a', 2.5e6), add(17, 'a', 40e6), add(18, 'b', 2.5e6), add(19, 'c', 40e6, ['5']), add(2, '', 40e6), add(3, '', 40e6)];
  const who = (chosen: string[] | null) => earsOf(all, chosen).map((s) => s.stream);
  assert.deepEqual(who(null), [2, 17, 18]);
  assert.deepEqual(who(['m16', 'm3', 'm19']), [3, 16]);
  assert.deepEqual(who([]), []);
  all[4].sweeping = true;
  all[1].centre = 5180e6;
  assert.deepEqual(who(null), [3, 16, 18]);
  all[0].sweeping = true; // (none of its host could: the widest)
  assert.deepEqual(who(null), [3, 17, 18]);
});

test('samples a host had no time for, before the search and in it: both counts are totals', () => {
  const s = newStation(16, 1), pct = () => Math.round(s.skipped);
  let banks = 1000, ring = 50, dropped = 5000; // (lost before this page came)
  const run = (n: number, ringMore: number, droppedMore: number) => {
    for (let k = 0; k < n; k++) {
      stationEvent(s, { type: 'elrs', slot: 16, dropped: (dropped += droppedMore) });
      stationEvent(s, { type: 'status', slot: 16, ring_dropped: (ring += ringMore), rx: { banks: (banks += 1000) } });
    }
  };
  stationEvent(s, { type: 'status', slot: 16, ring_dropped: ring, rx: { banks } }); // (before its first elrs event)
  run(30, 0, 0);
  assert.equal(pct(), 0);
  run(30, 0, 50);
  assert.equal(pct(), 5);
  run(30, 0, 50); // (steady)
  assert.equal(pct(), 5);
  run(30, 140, 60);
  assert.equal(pct(), 20);
  banks = ring = dropped = 0; // (its node restarted)
  run(30, 0, 0);
  assert.equal(pct(), 0);
});

test('levels compare between Realtek adapters, not with a MediaTek card', () => {
  const st = (pid: number) => { const s = newStation(2, 1); stationEvent(s, { type: 'caps', slot: 2, open: true, pid }); return s; };
  assert.ok(levelsCompare(st(0xb812), st(0xc812)) && levelsCompare(st(0x7961), st(0x7961)));
  assert.ok(!levelsCompare(st(0x7961), st(0xb812)) && !levelsCompare(st(0x7961), st(0x0616)));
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

test('the scale follows the weakest station heard, not its all-zero samples', () => {
  const st = (val: number, at = 1000, gain = 20) => Object.assign(newStation(2, 1), { val: [val], at: [at], gain, df: 1e6 / 100 });
  const at = (...list: ReturnType<typeof st>[]) => weakest(list, 0, 2000, 5000);
  assert.equal(at(st(-70), st(-90)), -90);
  assert.equal(at(st(-90), st(-70)), -90);
  assert.equal(at(st(-70), st(-90, -4000)), -70); // heard too long ago
  assert.equal(at(st(-70), st(-150 + 20 - 20)), -70); // zeros: -150 dBFS a bin, per MHz, less the gain
  assert.equal(at(st(-70), st(-150 + 20, 1000, 0)), -70);
  assert.equal(at(st(-150)), -150); // (alone: as it is)
  assert.ok(Number.isNaN(at()));
});
