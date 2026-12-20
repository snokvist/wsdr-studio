// SPDX-License-Identifier: GPL-2.0-only
// The band ruler's channel axis, the Spectral Map's sweep plans and the channel survey.
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { RANGES, chanRuns, fitRange, freqAt, heardRange, pos, rangeOf, rangesFor, stretchesOf, stretchesOfChans, sweepPlan, type Range } from '../src/bands';
import type { Device, Row } from '../src/protocol';
import { CHANNELS, bandOfChan, centre, chName } from '../src/channels';
import { survey } from '../src/survey';
import { bandOfChans, bandsOf, chanShort, rateOf } from '../src/util';

const ranges = Object.keys(RANGES) as Range[];
const dev = (max_msps: number, gapped_msps = 0, pid = 0xb812): Device => ({
  pid, model: 'RTL8812BU', chip: 'RTL8822B', bus: 6, port: '1', speed_mbps: max_msps >= 40 ? 5000 : 480,
  controller: '', driver: 'usbfs', can_open: true, max_msps, gapped_msps,
});

const mt: Device = { ...dev(80, 0, 0x0616), model: 'MT7922', chip: 'MT7922', port: 'pci', min_msps: 40, bands: ['2.4', '5', '6'] };

test('the axis: freqAt and pos are inverse and in order', () => {
  for (const r of ranges) {
    let last = -1;
    for (let i = 0; i <= 200; i++) {
      const x = i / 200, f = freqAt(r, x);
      assert.ok(Math.abs(pos(r, f) - x) < 1e-9, `${r}: pos(freqAt(${x}))`);
      assert.ok(f >= last, `${r}: frequencies rise along the axis`);
      last = f;
    }
  }
});

test('the axis: every channel cell is equally wide within a range', () => {
  for (const r of ranges)
    for (const g of RANGES[r].groups) {
      const w = g.chans.map((c) => pos(r, centre(c) + g.half) - pos(r, centre(c) - g.half));
      for (const x of w) assert.ok(Math.abs(x - w[0]) < 1e-9, `${r}/${g.name}: cells alike`);
    }
});

test('sweep plans: every channel MHz inside a step, centres unique and tunable, gapped only when allowed', () => {
  const cases: [string, Device, boolean][] = [
    ['8812BU on USB 3', dev(40), false],
    ['8812BU on USB 2', dev(5, 40), false],
    ['8812BU on USB 2, gapped allowed', dev(5, 40), true],
    ['8812BU on USB 3, gapped 80 offered', dev(40, 80), false],
    ['8812BU on USB 3, gapped 80 allowed', dev(40, 80), true],
    ['MT7922, gapped 160 allowed', { ...mt, gapped_msps: 160 }, true],
  ];
  for (const [name, d, gappedOk] of cases)
    for (const r of rangesFor(bandsOf(d))) {
      const p = sweepPlan(r, d, gappedOk)!;
      assert.equal(new Set(p.centres).size, p.centres.length, `${name} ${r}: unique centres`);
      assert.equal(p.gapped, gappedOk && (d.gapped_msps ?? 0) > Math.min(40, d.max_msps), `${name} ${r}: gapped only when allowed`);
      if (p.gapped) assert.equal(p.fs, (d.gapped_msps ?? 0) * 1e6, `${name} ${r}: the widest gapped span`);
      assert.equal(rateOf(p.rate_sel), p.fs, `${name} ${r}: rate matches the span`);
      if (p.fs === 40e6)
        for (const c of p.centres) assert.ok(c < 3.7e9 ? c >= 2422e6 && c <= 2462e6 : c >= 5090e6 && c <= 6155e6, `${name} ${r}: ${c / 1e6} tunable at 40 MHz`);
      if (p.fs === 80e6)
        for (const c of p.centres) assert.ok(c < 3.7e9 ? c >= 2442e6 && c <= 2462e6 : c >= 5110e6 && c <= 6135e6, `${name} ${r}: ${c / 1e6} tunable at 80 MHz`);
      // a margin inside the capture where the filter is flat (none for 5 MHz steps: they only abut;
      // 80 MHz: the -6 dB edges are at about +-37.5 MHz)
      const margin = p.fs >= 80e6 ? 2.5e6 : p.fs >= 20e6 ? 1e6 : 0;
      for (const g of RANGES[r].groups)
        for (let f = centre(g.chans[0]) - g.half + 0.5e6; f < centre(g.chans[g.chans.length - 1]) + g.half; f += 1e6)
          assert.ok(p.centres.some((c) => Math.abs(f - c) <= p.fs / 2 - margin && Math.abs(f - c) <= p.step / 2 + 2.5e6), `${name} ${r}: ${f / 1e6} MHz heard`);
    }
});

test('6 GHz: channels 1-93, their own numbers inside the app, offered only to an adapter that has it', () => {
  const six = RANGES['6'].groups.flatMap((g) => g.chans);
  assert.deepEqual(six.map(chName).slice(0, 3).concat(chName(six.at(-1)!)), ['1', '5', '9', '93']);
  assert.equal(centre(six[0]), 5955e6);
  assert.equal(centre(six.at(-1)!), 6415e6);
  const all = (['2.4', '5', '6'] as Range[]).flatMap((r) => RANGES[r].groups.flatMap((g) => g.chans));
  assert.equal(new Set(all).size, all.length, 'no number twice over the bands');
  for (const r of ['2.4', '5', '6'] as const) assert.ok(RANGES[r].groups.every((g) => g.chans.every((c) => bandOfChan(c) === r)));
  assert.equal(chanShort(CHANNELS.find((c) => c.centre === 5955e6)!), '6 GHz ch 1');
  assert.deepEqual(rangesFor(['2.4', '5']), ['2.4', '5', 'u12', 'u2e', 'u3']);
  assert.deepEqual(rangesFor(['5']), ['5', 'u12', 'u2e', 'u3']);
  assert.deepEqual(rangesFor(bandsOf(mt)), ['2.4', '5', 'u12', 'u2e', 'u3', '6']);
  assert.equal(heardRange('6', dev(40)), '5');
  assert.equal(heardRange('6', mt), '6');
  assert.equal(heardRange('2.4', { ...dev(5), bands: ['5'] }), '5');
  assert.deepEqual([5900e6, 5924e6, 5925e6, 6440e6].map(rangeOf), ['u3', 'u3', '6', '6']);
});

test('sweep plans on the MT7922: 6 GHz heard whole; every centre within what it tunes', () => {
  for (const r of rangesFor(bandsOf(mt))) {
    const p = sweepPlan(r, mt, false)!;
    assert.equal(p.fs, 40e6);
    assert.equal(new Set(p.centres).size, p.centres.length);
    for (const c of p.centres)
      assert.ok((c >= 2390e6 && c <= 2500e6) || (c >= 5150e6 && c <= 5850e6) || (c >= 5925e6 && c <= 6440e6), `${r}: ${c / 1e6}`);
  }
  const p = sweepPlan('6', mt, false)!;
  for (let f = 5945.5e6; f < 6425e6; f += 1e6)
    assert.ok(p.centres.some((c) => Math.abs(f - c) <= 19e6 && Math.abs(f - c) <= p.step / 2 + 2.5e6), `${f / 1e6} MHz heard`);
  assert.equal(p.centres.length, 14);
});

test('sweep plans on the MT7921: as the MT7922 at 2.4 and 5 GHz, no 6 GHz', () => {
  const m21: Device = { ...mt, pid: 0x7961, model: 'MT7921', chip: 'MT7921', bands: ['2.4', '5'] };
  assert.deepEqual(rangesFor(bandsOf(m21)), ['2.4', '5', 'u12', 'u2e', 'u3']);
  assert.equal(heardRange('6', m21), '5');
  for (const r of rangesFor(bandsOf(m21))) assert.deepEqual(sweepPlan(r, m21, false), sweepPlan(r, mt, false));
});

test('channels 68-96: cells between UNII-2 and UNII-2e, swept straight through', () => {
  for (const r of ['5', 'u12', 'u2e'] as Range[]) {
    const chans = RANGES[r].groups.flatMap((g) => g.chans);
    // no break: each channel's cell starts where the one before it ends
    for (let i = 1; i < chans.length; i++)
      if (chans[i - 1] >= 64 && chans[i] <= 100)
        assert.ok(Math.abs(pos(r, centre(chans[i]) - 10e6) - pos(r, centre(chans[i - 1]) + 10e6)) < 1e-9, `${r}: ch ${chans[i - 1]} | ${chans[i]}`);
  }
  const p = sweepPlan('5', dev(40), false)!;
  for (let f = 5330e6; f <= 5490e6; f += 1e6) assert.ok(p.centres.some((c) => Math.abs(f - c) <= 19e6), `${f / 1e6} MHz swept`);
});

test('the header and marker channels are the ruler cells', () => {
  for (const band of ['2.4', '5', '6'] as const)
    assert.deepEqual(
      CHANNELS.filter((c) => c.width === 20 && c.band === band).map((c) => c.ch),
      RANGES[band].groups.flatMap((g) => g.chans),
    );
});

test('sweep plans: no adapter, no plan', () => {
  assert.equal(sweepPlan('5', undefined, false), null);
});

// a row of 8192 bins at 40 MS/s around `c`, noise at -80 dBFS (+-1 dB), plus flat blocks
const row = (c: number, blocks: [number, number, number][] = [], gen = 0): Row => {
  const bins = 8192, df = 40e6 / bins, f0 = c - 20e6 + df / 2;
  const avg = new Float32Array(bins), max = new Float32Array(bins);
  for (let i = 0; i < bins; i++) {
    const f = f0 + i * df;
    let v = -80 + Math.sin(i * 12.9898) * 1; // deterministic ripple
    for (const [lo, hi, db] of blocks) if (f >= lo && f <= hi) v = Math.max(v, db);
    avg[i] = v - 5;
    max[i] = v;
  }
  return { slot: 0, path: 0, gapped: false, offset: false, gen, seq: 0, bins, t: 0, f0, df, avg, max };
};

test('survey: noise alone stays near 0 dB; a channel with a signal stands out', () => {
  const s = new Map<number, number>();
  for (let i = 0; i < 4; i++) survey(s, Object.assign(row(5190e6, [[5172e6, 5188e6, -50]]), { t: i * 0.2 }));
  assert.ok((s.get(36) ?? 0) > 20, `ch 36 with a -50 dBFS block: ${s.get(36)}`);
  assert.ok((s.get(44) ?? 0) < 6, `ch 44, noise only: ${s.get(44)}`);
});

test('survey: covers the ruler cells outside Wi-Fi too (ch 68-96)', () => {
  const s = new Map<number, number>();
  for (let i = 0; i < 4; i++) survey(s, Object.assign(row(5370e6, [[5352e6, 5368e6, -50]]), { t: i * 0.2 }));
  assert.ok((s.get(72) ?? 0) > 20, `ch 72 with a -50 dBFS block: ${s.get(72)}`);
  assert.ok((s.get(80) ?? 0) < 6, `ch 80, noise only: ${s.get(80)}`);
});

test('survey: one row alone does not count (two rows must agree)', () => {
  const s = new Map<number, number>();
  survey(s, row(5190e6, [[5172e6, 5188e6, -50]]));
  assert.equal(s.get(36), undefined);
});

test('plan picks: stretches merge neighbours and split at a channel left out', () => {
  // a whole range: the groups' stretches as before (touching groups, and UNII-2e to UNII-3's 5 MHz gap, merge)
  assert.deepEqual(stretchesOf('u12'), [[5170e6, 5410e6]]);
  assert.deepEqual(stretchesOf('5'), [[5170e6, 5895e6]]);
  assert.deepEqual(stretchesOf('2.4'), [[2409.5e6, 2474.5e6]]);
  // 36 and 44 without 40: two stretches; 2.4 GHz 1 and 3 without 2 too
  assert.deepEqual(stretchesOfChans([36, 44]), [[5170e6, 5190e6], [5210e6, 5230e6]]);
  assert.deepEqual(stretchesOfChans([1, 3]), [[2409.5e6, 2414.5e6], [2419.5e6, 2424.5e6]]);
  // 144 and 149: neighbours across the UNII gap
  assert.deepEqual(stretchesOfChans([144, 149]), [[5710e6, 5755e6]]);
  // the order picked does not matter; 64 and 100 are neighbours only with 68-96 between them picked
  assert.deepEqual(stretchesOfChans([44, 36, 40]), stretchesOfChans([36, 40, 44]));
  assert.deepEqual(stretchesOfChans([64, 100]), [[5310e6, 5330e6], [5490e6, 5510e6]]);
  assert.equal(fitRange(stretchesOfChans([36, 40])), 'u12');
  assert.equal(fitRange(stretchesOfChans([36, 149])), '5');
  assert.equal(fitRange(stretchesOfChans([6])), '2.4');
  assert.equal(fitRange([]), undefined);
  // 6 GHz: its own stretch, range and band; as text by its own numbers
  assert.deepEqual(stretchesOf('6'), [[5945e6, 6425e6]]);
  assert.equal(fitRange(stretchesOfChans([191, 195])), '6');
  assert.equal(bandOfChans([191, 195]), '6');
  assert.equal(chanRuns([191, 195, 199, 283]), '1–9, 93');
  // as text: runs of neighbouring cells, in band order
  assert.equal(chanRuns([149, 36, 40, 44, 48]), '36–48, 149');
  assert.equal(chanRuns([64, 68]), '64–68');
  assert.equal(chanRuns([6]), '6');
  assert.equal(chanRuns([]), '');
});
