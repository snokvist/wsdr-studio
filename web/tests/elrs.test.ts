// SPDX-License-Identifier: GPL-2.0-only
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { test } from 'node:test';
import { ElrsStore, elrsText, isYours, md5, seedOfPhrase, switchOf, telemetryOf, telemetryReader, type ElrsEvent, type ElrsPacket, type ElrsRaw } from '../src/look/elrs';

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

// ---- telemetry ------------------------------------------------------------------------------------------------
// CRSF's CRC-8 (polynomial 0xD5), written apart from the page's
const crc = (b: number[]) => b.reduce((c, x) => { c ^= x; for (let k = 0; k < 8; k++) c = c & 0x80 ? ((c << 1) ^ 0xd5) & 0xff : (c << 1) & 0xff; return c; }, 0);
const crsfFrame = (type: number, payload: number[]) => [0xc8, payload.length + 2, type, ...payload, crc([type, ...payload])];
// A frame as the receiver sends it: chunks of 5 bytes under the headers 1, 2, ... and 0 for the last (one chunk: 1, then an empty 0)
function chunks(frame: number[]): number[][] {
  const out: number[][] = [];
  for (let o = 0; o < frame.length; o += 5) out.push([...frame.slice(o, o + 5), 0, 0, 0, 0].slice(0, 5));
  if (out.length === 1) out.push([0, 0, 0, 0, 0]);
  return out.map((c, i) => [(((i + 1) % out.length) << 2) | 2, ...c]);
}
const SLOT = 0.016; // the receiver's turn: every 4th packet at 250 Hz
const tlm = (tUtc: number, bytes: number[], rate = 250): ElrsPacket => ({ slot: 0, t: tUtc - 100, tUtc, mhz: 2431.4, id: ID, rate, ptype: 3, db: 20, us: 3400, tlm: bytes, colour: 0 });
const stats = (dbm: number, dbm2: number, lq: number, snr4: number, match = true) => [1, -dbm, -dbm2 | (match ? 0x80 : 0), lq, snr4 & 0xff, 0];
// packets one turn apart from `at`; null: a turn whose packet was not seen
const turns = (at: number, list: (number[] | null)[]) => list.flatMap((b, i) => (b ? [tlm(at + i * SLOT, b)] : []));
const read = (pk: ElrsPacket[]) => { const r = telemetryReader(); telemetryOf(pk, r); return r.out; };

const battery = crsfFrame(0x08, [0, 119, 0, 23, 0, 4, 210, 56]); // 11.9 V, 2.3 A, 1234 mAh, 56 %
const attitude = crsfFrame(0x1e, [0xfe, 0xa3, 0x01, 0xb5, 0xc9, 0x7c]); // -349, 437, -13956 (rad x 10000): -2.0, 2.5, -80.0 degrees
const mode = crsfFrame(0x21, [...new TextEncoder().encode('STAB*'), 0]);

test('telemetry: link statistics', () => {
  assert.deepEqual(read([tlm(T0, stats(-42, 0, 100, 52))]).heard, { dbm: -42, dbm2: null, lq: 100, snr: 13, match: true });
  assert.deepEqual(read([tlm(T0, stats(-97, -101, 73, -18, false))]).heard, { dbm: -97, dbm2: -101, lq: 73, snr: -4.5, match: false });
  // the newest one stays
  assert.equal(read([tlm(T0, stats(-42, 0, 100, 52)), tlm(T0 + SLOT, stats(-45, 0, 99, 50))]).heard!.dbm, -45);
});

test('telemetry: CRSF frames from their chunks', () => {
  assert.equal(battery.length, 12);
  assert.equal(attitude.length, 10);
  const t = read(turns(T0, [...chunks(battery), ...chunks(attitude), stats(-42, 0, 100, 52), ...chunks(mode)]));
  assert.deepEqual(t.battery, { volts: 11.9, amps: 2.3, mah: 1234, percent: 56 });
  assert.deepEqual([t.attitude!.pitch, t.attitude!.roll, t.attitude!.yaw].map((v) => v.toFixed(1)), ['-2.0', '2.5', '-80.0']);
  assert.equal(t.mode, 'STAB*');
  assert.deepEqual(t.other, []);
  assert.equal(t.heard!.lq, 100);
  // every chunk sent twice (not confirmed the first time), and link statistics between two chunks
  const [b1, b2, b0] = chunks(battery);
  assert.deepEqual(read(turns(T0, [b1, b1, b2, stats(-42, 0, 100, 52), b2, b0, b0])).battery, t.battery);
  // a frame of one chunk, and a type that is named only
  const small = crsfFrame(0x0b, [7]);
  assert.equal(chunks(small).length, 2);
  assert.deepEqual(read(turns(T0, [...chunks(small), ...chunks(crsfFrame(0x02, Array<number>(15).fill(1)))])).other, [0x0b, 0x02]);
  // what was read stays when later packets hold nothing new
  const keep = telemetryReader();
  telemetryOf(turns(T0, chunks(mode)), keep);
  telemetryOf(turns(T0 + 9, [stats(-50, 0, 90, 40)]), keep);
  assert.deepEqual([keep.out.mode, keep.out.heard!.dbm], ['STAB*', -50]);
  // a frame over two calls
  const two = telemetryReader();
  telemetryOf(turns(T0, chunks(battery).slice(0, 2)), two);
  assert.equal(two.out.battery, undefined);
  telemetryOf(turns(T0 + 2 * SLOT, chunks(battery).slice(2)), two);
  assert.deepEqual(two.out.battery, t.battery);
  // a slow link: 50 Hz, the receiver's turn every 64th packet (1.28 s), a battery frame over 2.6 s
  assert.deepEqual(read(chunks(battery).map((c, i) => tlm(T0 + i * 1.28, c, 50))).battery, t.battery);
});

test('telemetry: which chunks make a frame', () => {
  const [b1, b2, b0] = chunks(battery), [a1, a0] = chunks(attitude), [m1, m0] = chunks(mode);
  // a frame whose last chunk was missed, then another, whole: the second one's first chunk is not the first one's again
  const next = read(turns(T0, [a1, null, m1, m0]));
  assert.deepEqual([next.attitude, next.mode], [undefined, 'STAB*']);
  // the chunks in another order, or one too many for the frame's length
  assert.equal(read(turns(T0, [b2, b1, b0])).battery, undefined);
  assert.equal(read(turns(T0, [b1, [(3 << 2) | 2, 0, 0, 0, 0, 0], b0])).battery, undefined);
  assert.equal(read(turns(T0, [b1, b2, [(3 << 2) | 2, 0, 0, 0, 0, 0], b0])).battery, undefined);
  assert.equal(read(turns(T0, [b1, b2, [(3 << 2) | 2, ...b0.slice(1)], [2, 9, 9, 9, 9, 9]])).battery, undefined); // (whole, with a chunk after its end)
  // a frame cut off by a new one's first chunk, which then goes on
  const cut = read(turns(T0, [b1, b2, a1, a0]));
  assert.ok(cut.attitude);
  assert.equal(cut.battery, undefined);
  // a length of 0 or 1 is no frame, whatever its checksum byte
  assert.deepEqual(read(turns(T0, [[(1 << 2) | 2, 0xc8, 0, 0, 0, 0], [2, 0, 0, 0, 0, 0]])).other, []);
  assert.deepEqual(read(turns(T0, [[(1 << 2) | 2, 0xc8, 1, 0, 0, 0], [2, 0, 0, 0, 0, 0]])).other, []);
  // the receiver's resync (index 63, no data) is no chunk
  assert.equal(read(turns(T0, [b1, [(63 << 2) | 2, 0, 0, 0, 0, 0], b2, b0])).battery, undefined);
});

test('telemetry: the turn is taken from the last gaps', () => {
  const [b1, b2, b0] = chunks(battery);
  const want = { volts: 11.9, amps: 2.3, mah: 1234, percent: 56 };
  // two copies of a packet 1 ms apart are not two turns: the chunks after them still come
  assert.deepEqual(read([tlm(T0, b1), tlm(T0 + 0.001, b1), tlm(T0 + SLOT, b2), tlm(T0 + 2 * SLOT, b0)]).battery, want);
  // the receiver's turns go from every 2nd packet to every 64th: after 6 of the new gaps the frames come again
  const at = (from: number, step: number, list: number[][]) => list.map((c, i) => tlm(from + i * step, c));
  const r = telemetryReader();
  telemetryOf(at(T0, 0.008, [b1, b2, b0, b1, b2, b0, b1, b2, b0]), r);
  assert.deepEqual(r.out.battery, want);
  r.out.battery = undefined;
  telemetryOf(at(T0 + 1, 0.256, [b1, b2, b0]), r);
  assert.equal(r.out.battery, undefined);
  telemetryOf(at(T0 + 2, 0.256, [b1, b2, b0, b1, b2, b0]), r);
  assert.deepEqual(r.out.battery, want);
  // link statistics every other turn ("Std"): the data packets are two turns apart, and a chunk sent twice
  // whose second copy was missed leaves four
  const ls = stats(-42, 0, 100, 52);
  assert.deepEqual(read(turns(T0, [ls, b1, ls, b2, ls, null, ls, b0])).battery, want);
});

test('telemetry: a missed chunk gives no frame', () => {
  const [b1, b2, b0] = chunks(battery), [a1, a0] = chunks(attitude);
  assert.equal(read(turns(T0, [b1, null, b0])).battery, undefined); // too short for its length
  assert.equal(read(turns(T0, [null, b2, b0])).battery, undefined);
  assert.equal(read(turns(T0, [b1, b2, null, a1, a0])).battery, undefined);
  assert.ok(read(turns(T0, [b1, b2, null, a1, a0])).attitude);
  const bad = [...b0];
  bad[1] ^= 1; // (the frame's byte 10: the battery's percent)
  assert.equal(read(turns(T0, [b1, b2, bad])).battery, undefined); // checksum
  // Two attitude frames whose first chunks leave the checksum in the same state: the first one's start with the
  // second one's end passes the checksum, with a pitch that was never sent. The two chunks are three turns apart
  // (the two between them were missed), which a frame's own chunks are not.
  let other: number[] | null = null;
  for (let v = 0; v < 65536 && !other; v++) {
    const f = crsfFrame(0x1e, [v >> 8, v & 255, 0x01, 0xb5, 0xc9, 0x7c]);
    if (f[9] === attitude[9] && v !== 0xfea3) other = f;
  }
  assert.ok(other);
  const [o1] = chunks(other!);
  const near = read([tlm(T0, a1), tlm(T0 + SLOT, a0), tlm(T0 + 2 * SLOT, o1), tlm(T0 + 3 * SLOT, a0)]); // (were they one turn apart)
  assert.notEqual(near.attitude!.pitch.toFixed(1), '-2.0');
  const far = read([tlm(T0, a1), tlm(T0 + SLOT, a0), tlm(T0 + 2 * SLOT, o1), tlm(T0 + 5 * SLOT, a0)]);
  assert.equal(far.attitude!.pitch.toFixed(1), '-2.0');
  // the same with the data packets two turns apart: one missed between them is near, two are far
  const std = (last: number) => read([tlm(T0, a1), tlm(T0 + 2 * SLOT, a0), tlm(T0 + 4 * SLOT, o1), tlm(T0 + last * SLOT, a0)]).attitude!.pitch.toFixed(1);
  assert.notEqual(std(8), '-2.0');
  assert.equal(std(10), '-2.0');
});

test('telemetry through the store: two streams, each with half the packets', () => {
  const s = new ElrsStore();
  const list = [...chunks(battery), stats(-42, 0, 100, 52), ...chunks(mode), ...chunks(attitude)];
  const raw = (i: number): ElrsRaw => [T0 + i * SLOT - 100, T0 + i * SLOT, 2431.4, ID, 250, 3, 20, 3400, ...list[i]];
  // stream 1's event comes first, with the later packets of each pair
  s.add(1, ev(T0 + 0.2, list.map((_, i) => i).filter((i) => i % 2 === 1).map(raw)), 200);
  s.add(0, ev(T0 + 0.2, list.map((_, i) => i).filter((i) => i % 2 === 0).map(raw)), 201);
  assert.equal(s.links(250)[0].tlm.attitude, undefined); // (the last packets: the scanning is not 0.1 s past them yet)
  s.add(1, ev(T0 + 0.4, []), 400);
  s.add(0, ev(T0 + 0.4, []), 401);
  const [l] = s.links(450);
  assert.equal(s.links(460)[0].tlm, l.tlm); // (read once: nothing changes on the next look)
  assert.deepEqual(l.tlm.battery, { volts: 11.9, amps: 2.3, mah: 1234, percent: 56 });
  assert.deepEqual([l.tlm.mode, l.tlm.heard!.dbm, l.tlm.attitude!.yaw.toFixed(1)], ['STAB*', -42, '-80.0']);
  // a packet without the bytes (an older backend) reads as none
  const o = new ElrsStore();
  o.add(0, ev(T0 + 0.2, [pk(T0, 2431.4, 20, 3)]), 200);
  assert.deepEqual(o.links(250)[0].tlm, { other: [] });
  // an older value does not come back: 12 V, then 11 V, read over several looks
  const v = new ElrsStore();
  const volts = (x: number) => chunks(crsfFrame(0x08, [0, x, 0, 0, 0, 0, 0, 50]));
  const seq = [...volts(120), ...volts(110)];
  for (let w = 1; w <= 5; w++) {
    v.add(0, ev(T0 + w / 5, seq.map((b, i): ElrsRaw => [T0 + i * 0.1 - 100, T0 + i * 0.1, 2431.4, ID, 250, 3, 20, 3400, ...b]).filter((_, i) => Math.floor(i / 2) === w - 1)), w * 200);
    v.links(w * 200 + 1);
  }
  v.add(0, ev(T0 + 1.4, []), 1400);
  assert.equal(v.links(1401)[0].tlm.battery!.volts, 11);
});

test('any number of streams: each packet once, from the stronger copy, when all have passed it', () => {
  const s = new ElrsStore(), got: ElrsPacket[] = [];
  s.listen((p) => got.push(...p));
  const raw = (t: number, mhz: number, db: number): ElrsRaw => [t, t, mhz, 0x1234, 50, 0, db, 10800, 1, 2, 3, 4, 0];
  const add = (slot: number, t_utc: number, nowMs: number, ...packets: ElrsRaw[]) => s.add(slot, { t_utc, channels: 40, packets, missed: [0, 0] }, nowMs);
  for (const slot of [0, 2, 5]) add(slot, 99.9, -100);
  add(0, 100.05, 0, raw(100, 2410.4, 10));
  add(2, 100.05, 1, raw(100.0005, 2410.4, 20), raw(100.02, 2450.4, 5));
  add(5, 100.05, 2, raw(99.9996, 2410.4, 15));
  add(0, 100.2, 200);
  add(2, 100.2, 201);
  assert.equal(got.length, 0); // (stream 5 may still have a better copy)
  add(5, 100.2, 202);
  assert.deepEqual(got.map((p) => [p.slot, p.mhz, p.db]), [[2, 2410.4, 20], [2, 2450.4, 5]]);
});

test('two hosts whose clocks differ: each packet still counts once', () => {
  const spans = { low: [0, 40], mid: [20, 60], high: [40, 80], most: [0, 60], rest: [20, 80] };
  const chan = (i: number) => (Math.floor(i / 4) * 37) % 80;
  // (the last: the second host's first adapter shares no channel with the first host, its second one does)
  for (const on of [[['', 'most'], ['n', 'rest']], [['', 'low'], ['n', 'high'], ['n', 'mid']]] as [string, keyof typeof spans][][]) {
    const heard = (slot: number, i: number) => chan(i) >= spans[on[slot][1]][0] && chan(i) < spans[on[slot][1]][1] && i % [11, 7, 13][slot] > 0; // (each misses some)
    for (const off of [0, 0.0023, -0.0043, 0.3]) {
      const s = new ElrsStore(), got: ElrsPacket[] = [];
      s.listen((p) => got.push(...p));
      for (let w = 0; w < 50; w++) // 10 s, the sticks and switches at rest: only the hops tell
        on.forEach(([host], slot) => {
          const packets: ElrsRaw[] = [], late = host ? off : 0;
          for (let i = w * 50; i < (w + 1) * 50; i++) {
            const t = T0 + i / 250 + late + (i % 3) * 5e-5, mhz = 2400.4 + chan(i);
            if (heard(slot, i)) packets.push(i % 4 === 3 ? pk(t, mhz, 20, 3) : stick(t, mhz, [500, 500, 0, 500], 0));
          }
          s.add(slot, ev(T0 + (w + 1) / 5 + late, packets), (w + 1) * 200 + slot, host);
        });
      let sent = 0;
      for (let i = 500; i < 2250; i++) if (on.some((_, slot) => heard(slot, i))) sent++;
      assert.equal(got.filter((p) => p.tUtc > T0 + 1.998 && p.tUtc < T0 + 8.998).length, sent, `${on.length} adapters, ${off} s apart`);
    }
  }
});
