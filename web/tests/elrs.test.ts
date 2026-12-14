// SPDX-License-Identifier: GPL-2.0-only
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { test } from 'node:test';
import { ElrsStore, elrsText, isYours, md5, seedOfPhrase, switchOf, type ElrsEvent, type ElrsPacket, type ElrsRaw } from '../src/look/elrs';

const utf8 = (s: string) => new TextEncoder().encode(s);
const T0 = 1.7e9; // the adapters' UTC clock (s); the rows' clock is 100 s behind it here
const ID = 0x1234; // a made-up link
const pk = (tUtc: number, mhz: number, db: number, ptype = 1, id = ID, rate = 250): ElrsRaw => [tUtc - 100, tUtc, mhz, id, rate, ptype, db, 3400];
const stick = (tUtc: number, mhz: number, ch: number[], sw: number): ElrsRaw => [tUtc - 100, tUtc, mhz, ID, 250, 0, 20, 3400, ch[0], ch[1], ch[2], ch[3], sw];
const ev = (t_utc: number, packets: ElrsRaw[], missed: [number, number] = [0, 0]): ElrsEvent => ({ t_utc, channels: 40, packets, missed });

// A link on the air from `from` to `to` (s after T0): `rate` packets a second, `every` on a channel before the
// next (a fixed walk over all 80), each 4th the receiver's. Stream i decodes those on channels spans[i][0]..[1]
// and sends an event every 0.2 s (also when it has no packet).
function air(s: ElrsStore, spans: [number, number][], from: number, to: number, rate = 250, every = 4) {
  const per = rate / 5;
  for (let w = Math.round(from * 5); w < Math.round(to * 5); w++)
    spans.forEach(([k0, k1], slot) => {
      const packets: ElrsRaw[] = [];
      for (let i = w * per; i < (w + 1) * per; i++) {
        const k = (Math.floor(i / every) * 37) % 80;
        if (k >= k0 && k <= k1) packets.push(pk(T0 + i / rate, 2400.4 + k, 20, i % 4 === 3 ? 3 : 0, ID, rate));
      }
      s.add(slot, ev(T0 + (w + 1) / 5, packets), (w + 1) * 200 + slot);
    });
}

test('md5, and a binding phrase’s link id', () => {
  const node = (b: Uint8Array) => new Uint8Array(createHash('md5').update(b).digest());
  for (const text of ['', 'abc', 'test phrase', 'x'.repeat(55), 'x'.repeat(56), 'x'.repeat(64), 'a longer made-up phrase, '.repeat(5), 'åäö ✓'])
    assert.deepEqual(md5(utf8(text)), node(utf8(text)), text);
  for (const phrase of ['test phrase', 'another made-up phrase', 'x'.repeat(80)]) {
    const uid = node(utf8(`-DMY_BINDING_PHRASE="${phrase}"`));
    assert.equal(seedOfPhrase(phrase), ((uid[4] << 8) | uid[5]) & 0x3fff);
  }
  const seed = seedOfPhrase('test phrase');
  assert.ok(isYours(seed, seed));
  assert.ok(isYours(seed ^ 3, seed)); // the firmware's version in the low bits
  assert.ok(!isYours(seed ^ 16, seed));
  assert.ok(!isYours(seed, null));
});

test('the switch byte: arm, the channel a packet carries, its position', () => {
  assert.deepEqual(switchOf(0x80), { arm: true, ch: 6, value: { pos: 'low', text: 'low' } });
  assert.deepEqual(switchOf(0x40), { arm: false, ch: 6, value: { pos: 'low', text: 'low' } }); // (bit 6: not a switch)
  assert.deepEqual(switchOf((2 << 3) | 7), { arm: false, ch: 8, value: { pos: 'mid', text: 'mid' } });
  assert.deepEqual(switchOf((5 << 3) | 5), { arm: false, ch: 11, value: { pos: 'high', text: 'high' } });
  assert.deepEqual(switchOf((1 << 3) | 3), { arm: false, ch: 7, value: { pos: 'mid', text: '3' } }); // a 6-position switch
  assert.deepEqual(switchOf(6 << 3), { arm: false, ch: 12, value: { pos: 'low', text: '0' } });
  assert.deepEqual(switchOf((6 << 3) | 9), { arm: false, ch: 12, value: { pos: 'mid', text: '9' } }); // 16 positions: bit 3 is the value's
  assert.deepEqual(switchOf(0x80 | (7 << 3) | 7), { arm: true, ch: 12, value: { pos: 'high', text: '15' } });
});

test('two streams: a packet both decoded counts once, a folded ghost goes, marks wait for the other stream', () => {
  const s = new ElrsStore(), marks: ElrsPacket[] = [];
  s.listen((m) => marks.push(...m));
  s.add(1, ev(T0, []), 0); // (B is scanning)
  // A: a packet on 2431.4, and the fold of a strong one B has on 2443.4, on the channel 40 MHz below
  s.add(0, ev(T0 + 0.2, [pk(T0 + 0.05, 2431.4, 20), pk(T0 + 0.054, 2403.4, 16)]), 200);
  assert.equal(marks.length, 0); // B's copies may still come
  s.add(1, ev(T0 + 0.2, [pk(T0 + 0.05002, 2431.4, 25), pk(T0 + 0.054, 2443.4, 28)]), 210);
  assert.deepEqual(marks.map((m) => [m.slot, m.mhz, m.db]), [[1, 2431.4, 25], [1, 2443.4, 28]]); // the stronger copies
  assert.equal(marks[0].also, T0 + 0.05 - 100); // A saw it on that channel too: its time on A's rows
  assert.equal(marks[1].also, undefined);      // (the fold was another channel)
  const [l] = s.links(210);
  assert.deepEqual([l.id, l.rate, l.colour, l.hopEvery], [ID, 250, 0, 4]);
  assert.deepEqual([l.hops[31], l.hops[43], l.hops[3]], [1, 1, 0]);
  // another link 1 ms after a packet of the first is not its copy; it gets the next colour
  s.add(0, ev(T0 + 0.4, [pk(T0 + 0.3, 2410.4, 20), pk(T0 + 0.301, 2410.4, 20, 1, ID + 1)]), 400);
  assert.deepEqual(s.links(400).map((x) => [x.id, x.colour]), [[ID, 0], [ID + 1, 1]]);

  // one stream alone: handed out at once, and a fold stays (a real packet on a wrong channel)
  const one = new ElrsStore(), got: ElrsPacket[] = [];
  one.listen((m) => got.push(...m));
  one.add(0, ev(T0 + 0.2, [pk(T0 + 0.1, 2431.4, 20), pk(T0 + 0.104, 2403.4, 16)]), 200);
  assert.equal(got.length, 2);
});

test('sticks, switches, levels and the receiver’s share', () => {
  const s = new ElrsStore();
  s.add(0, ev(T0 + 0.2, [
    stick(T0 + 0.1, 2431.4, [1, 2, 3, 4], (1 << 3) | 5),
    stick(T0 + 0.104, 2431.4, [5, 6, 7, 8], 0x80 | (6 << 3) | 9),
    stick(T0 + 0.108, 2431.4, [498, 611, 387, 520], 0x80 | 7),
    pk(T0 + 0.112, 2431.4, 10, 3),
  ], [7, 1]), 200);
  const [l] = s.links(200);
  assert.deepEqual(l.sticks, [498, 611, 387, 520]);
  assert.equal(l.arm, true);
  assert.deepEqual(l.sw.map((x) => x?.text ?? null), ['mid', 'high', null, null, null, null, '9']);
  assert.deepEqual([l.txDb, l.rxDb, l.telemetry, l.us], [20, 10, 0.25, 3400]);
  assert.equal(l.decoded, 80); // 4 packets and 1 burst of that length with none (the 7 were 50 Hz ones)
  assert.equal(l.hops[31], 1); // one stay on the channel
  assert.ok(!l.yours);
  s.own(ID ^ 2);
  assert.ok(s.links(200)[0].yours);
  assert.equal(elrsText({ slot: 0, t: 0, tUtc: 0, mhz: 2431.4, id: ID, rate: 250, ptype: 0, db: 20, us: 3400, ch: [498, 611, 387, 520], sw: 0, colour: 0 }, false),
    'ELRS 250 Hz · 2431.4 MHz · stick data 498 611 387 520');
  assert.equal(elrsText({ slot: 0, t: 0, tUtc: 0, mhz: 2440.4, id: ID, rate: 50, ptype: 3, db: 20, us: 10800, colour: 0 }, true),
    'ELRS 50 Hz · your link · 2440.4 MHz · telemetry (receiver)');
});

test('packets seen: one adapter has half the channels, two have nearly all', () => {
  const a = new ElrsStore();
  air(a, [[2, 41]], 0, 3);
  const [one] = a.links(3000);
  assert.ok(one.seen >= 45 && one.seen <= 55, `${one.seen}`);
  assert.equal(one.decoded, 100);
  assert.ok(Math.abs(one.telemetry - 0.25) < 0.01);
  assert.equal(one.hops.filter((n) => n > 0).length, 40);
  const b = new ElrsStore();
  air(b, [[2, 41], [42, 79]], 0, 3);
  const [two] = b.links(3001);
  assert.ok(two.seen >= 95 && two.seen <= 99, `${two.seen}`); // 78 of 80
  assert.equal(two.hops.filter((n) => n > 0).length, 78);
  const c = new ElrsStore();
  air(c, [[0, 79]], 0, 3, 50, 2);
  const [slow] = c.links(3000);
  assert.deepEqual([slow.rate, slow.hopEvery], [50, 2]);
  assert.ok(slow.seen >= 99, `${slow.seen}`);
});

test('lost after 2 s without a packet, gone after 60', () => {
  const s = new ElrsStore();
  air(s, [[0, 79]], 0, 3);
  assert.equal(s.links(3000)[0].lost, false);
  // the adapter stopped: no events, the caller's clock goes on
  assert.equal(s.links(4500)[0].lost, false);
  const late = s.links(15000)[0];
  assert.ok(late.lost && Math.round(late.quiet) === 12);
  assert.ok(late.sticks === null && late.hops.some((n) => n > 0) && late.txDb === null); // (data packets: no sticks; its last channels stay)
  assert.equal(s.links(64000).length, 0);
  // the transmitter switched off: events go on without its packets
  const on = new ElrsStore();
  air(on, [[0, 79]], 0, 3);
  for (let w = 16; w <= 30; w++) on.add(0, ev(T0 + w / 5, []), w * 200);
  assert.ok(on.links(6000)[0].lost);
  for (let w = 31; w <= 320; w++) on.add(0, ev(T0 + w / 5, []), w * 200);
  assert.equal(on.links(64000).length, 0);
  on.add(0, ev(T0 + 65, [pk(T0 + 64.9, 2431.4, 20)]), 65000);
  on.clear();
  assert.equal(on.links(65000).length, 0);
});
