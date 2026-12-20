// SPDX-License-Identifier: GPL-2.0-only
// ExpressLRS (Look for: ELRS): from the backend's "elrs" events (src/engine.cpp: the packets decoded in one
// stream's samples, every 0.2 s) to the links on the air. The two views' streams are merged (a packet both
// adapters decoded counts once), and each link keeps its sticks, switches, levels, hop channels and what its
// receiver sends back. No React
// here (tests/elrs.test.ts); the panel is ElrsPanel.tsx, the marks are display.ts's.

export const LINK_COLOUR = ['#7fffd4', '#ffb86b']; // a link's marks, by the order the links were found (then again)

// MD5 (RFC 1321) of some bytes
export function md5(msg: Uint8Array): Uint8Array {
  const S = [7, 12, 17, 22, 5, 9, 14, 20, 4, 11, 16, 23, 6, 10, 15, 21];
  const n = msg.length, len = (((n + 8) >> 6) + 1) << 6; // the message, 0x80, zeros, its length in bits: whole 64-byte blocks
  const buf = new Uint8Array(len), v = new DataView(buf.buffer);
  buf.set(msg);
  buf[n] = 0x80;
  v.setUint32(len - 8, (n << 3) >>> 0, true);
  v.setUint32(len - 4, Math.floor(n / 2 ** 29), true);
  const h = [0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476];
  for (let o = 0; o < len; o += 64) {
    let [a, b, c, d] = h;
    for (let i = 0; i < 64; i++) {
      const [f, g] = i < 16 ? [(b & c) | (~b & d), i] : i < 32 ? [(d & b) | (~d & c), (5 * i + 1) % 16] : i < 48 ? [b ^ c ^ d, (3 * i + 5) % 16] : [c ^ (b | ~d), (7 * i) % 16];
      const x = (f + a + Math.floor(Math.abs(Math.sin(i + 1)) * 2 ** 32) + v.getUint32(o + 4 * g, true)) | 0, s = S[(i >> 4) * 4 + (i % 4)];
      [a, d, c, b] = [d, c, b, (b + ((x << s) | (x >>> (32 - s)))) | 0];
    }
    [a, b, c, d].forEach((x, i) => (h[i] = (h[i] + x) | 0));
  }
  const out = new Uint8Array(16);
  h.forEach((x, i) => new DataView(out.buffer).setUint32(4 * i, x, true));
  return out;
}

// The link id a binding phrase gives: ExpressLRS takes the first 6 bytes of the MD5 of its build flag as the
// link's UID, and the last two of those (14 bits) seed the checksum of its packets, which is how the backend
// tells links apart.
export function seedOfPhrase(phrase: string): number {
  const uid = md5(new TextEncoder().encode(`-DMY_BINDING_PHRASE="${phrase}"`));
  return ((uid[4] << 8) | uid[5]) & 0x3fff;
}
// A link is that phrase's when its id is the seed but for the low bits (the firmware XORs its version number into them)
export const isYours = (id: number, seed: number | null) => seed !== null && (id ^ seed) < 16;

// A packet as an event carries it: its start (s) on the rows' clock, the same on its host's UTC clock, its
// channel (MHz: 2400.4 + k, k = 0..79), its link's id, the link's rate (Hz), its type (0 sticks,
// 1 data, 2 sync, 3 telemetry: the receiver's; the rest are the transmitter's), dB over its channel's noise
// floor, airtime (us); a stick packet adds channels 1-4 (0..1023) and its switch byte, a telemetry packet its
// 6 content bytes (telemetryOf).
export type ElrsRaw = [t: number, tUtc: number, mhz: number, id: number, rate: number, ptype: number, db: number, us: number, ...more: number[]];
// t_utc: the stream's samples are scanned up to here (its clock); missed: bursts as long as a 50 / 250 Hz
// packet that gave none, since the stream's last event
export type ElrsEvent = { t_utc: number; channels: number; packets: ElrsRaw[]; missed: [number, number] };
// A packet after the merge. slot: the stream it is from (the stronger copy's); also: the other stream decoded
// it too, on the same channel: its start on that stream's rows (a mark in both views); colour: its link's.
export type ElrsPacket = {
  slot: number; t: number; tUtc: number; mhz: number; id: number; rate: number; ptype: number; db: number; us: number;
  ch?: number[]; sw?: number; tlm?: number[]; also?: number; colour: number;
};

// A switch channel: where its pips stand, and the word or number under them
export type Switch = { pos: 'low' | 'mid' | 'high'; text: string };
// A stick packet's switch byte ("hybrid" switches). Bit 7: channel 5 (arm). Bits 5..3 say which other channel
// this packet carries: 0..5: channel 6 + that, its position in bits 2..0 (0 low, 7 middle, 5 high; a 6-position
// switch's other positions are 1..4); 6 or 7: channel 12, 16 positions in bits 3..0. (Bit 6 is a status bit.)
export function switchOf(sw: number): { arm: boolean; ch: number; value: Switch } {
  const arm = (sw & 0x80) !== 0, idx = (sw >> 3) & 7;
  if (idx >= 6) {
    const v = sw & 15;
    return { arm, ch: 12, value: { pos: v === 0 ? 'low' : v === 15 ? 'high' : 'mid', text: String(v) } };
  }
  const v = sw & 7, pos = v === 0 ? 'low' : v === 5 ? 'high' : 'mid';
  return { arm, ch: 6 + idx, value: { pos, text: v === 0 || v === 5 || v === 7 ? pos : String(v) } };
}

// The waterfall's hover text of a packet: "ELRS 250 Hz · 2431.4 MHz · stick data 498 611 387 520"
export function elrsText(p: ElrsPacket, yours: boolean): string {
  const what = p.ch ? `stick data ${p.ch.join(' ')}` : p.ptype === 3 ? 'telemetry (receiver)' : p.ptype === 2 ? 'sync' : 'data';
  return `ELRS ${p.rate} Hz${yours ? ' · your link' : ''} · ${p.mhz.toFixed(1)} MHz · ${what}`;
}

// What a link's receiver sends back, each the last one decoded. heard: the transmitter as the receiver hears
// it (dBm; dbm2: its second antenna's, null with one; link quality %; SNR dB; match: the transmitter's model
// number is the one it is bound to). The rest is the flight controller's, in CRSF frames: battery, flight mode,
// attitude (degrees); other: the types of the frames whose contents are not read.
export type Telemetry = {
  heard?: { dbm: number; dbm2: number | null; lq: number; snr: number; match: boolean };
  battery?: { volts: number; amps: number; mah: number; percent: number };
  mode?: string;
  attitude?: { pitch: number; roll: number; yaw: number };
  other: number[];
};

// CRSF's checksum of b[from..to): CRC-8, polynomial 0xD5
function crc8(b: number[], from: number, to: number): number {
  let c = 0;
  for (let i = from; i < to; i++) {
    c ^= b[i];
    for (let k = 0; k < 8; k++) c = c & 0x80 ? ((c << 1) ^ 0xd5) & 0xff : (c << 1) & 0xff;
  }
  return c;
}

// A CRSF frame put together from its chunks: address, length (of what follows), type, payload, checksum.
// Whole numbers are big-endian. A frame that would not need all the chunks that came (two chunks: or only the
// first, the second being the empty one), or whose checksum is wrong, is one put together from two (a chunk was
// missed): it is left out.
function crsf(f: number[], into: Telemetry) {
  const len = f[1], end = len + 2;
  if (!(len >= 2 && end <= f.length && end > f.length - (f.length === 10 ? 10 : 5)) || crc8(f, 2, end - 1) !== f[end - 1]) return;
  const type = f[2], d = f.slice(3, end - 1), u16 = (i: number) => (d[i] << 8) | d[i + 1], i16 = (i: number) => (u16(i) << 16) >> 16;
  if (type === 0x08 && d.length >= 8) into.battery = { volts: u16(0) / 10, amps: u16(2) / 10, mah: (d[4] << 16) | u16(5), percent: d[7] };
  else if (type === 0x1e && d.length >= 6) {
    const deg = (i: number) => (i16(i) / 10000) * (180 / Math.PI); // (radians x 10000)
    into.attitude = { pitch: deg(0), roll: deg(2), yaw: deg(4) };
  } else if (type === 0x21) {
    const z = d.indexOf(0);
    into.mode = String.fromCharCode(...d.slice(0, z < 0 ? d.length : z).filter((c) => c >= 32 && c < 127));
  } else if (!into.other.includes(type)) into.other.push(type);
}

// A link's telemetry as it is read: what has been read (out), and where the reading is in a frame. frame: the
// chunks so far; want: the index due next; at: the last data packet's time; gaps: the last 6 times between two
// data packets (more would hold on to the old turn for seconds when a link's telemetry slows down).
export type TelemetryReader = { out: Telemetry; frame: number[]; want: number; at: number; gaps: number[] };
export const telemetryReader = (): TelemetryReader => ({ out: { other: [] }, frame: [], want: 1, at: -Infinity, gaps: [] });

// Reads the telemetry in one link's packets: each packet once, in time order, after those of the calls before.
// A telemetry packet's 6 bytes: a header (bits 1..0: 1 link statistics, 2 data; the rest: a data chunk's
// index), then 5. Link statistics fit one packet: -dBm in 7 bits and the antenna in use, the same of antenna 2
// and the model match, link quality in 7 bits, SNR x 4 (signed), one free. Data is a CRSF frame in chunks of 5
// bytes, numbered 1, 2, ... with the last one 0 (a frame of one chunk: 1, then an empty 0); the receiver sends
// a chunk again until the transmitter has confirmed it. With one adapter 4 packets in 10 are not seen, so a
// frame may start and another end with nothing seen between: a chunk is the next of its frame only when it
// comes no later than one missed data packet could explain (data packets are a turn apart: the least of the
// last gaps between two; with link statistics every other turn that is two of the receiver's turns), and the
// same index again is the same chunk only with the same bytes.
export function telemetryOf(pk: ElrsPacket[], r: TelemetryReader) {
  for (const p of pk) {
    const b = p.tlm;
    if (!b) continue;
    const kind = b[0] & 3, k = b[0] >> 2, data = b.slice(1);
    if (kind === 1) {
      const sign = (v: number) => (v << 24) >> 24;
      r.out.heard = { dbm: -(b[1] & 127), dbm2: b[2] & 127 ? -(b[2] & 127) : null, lq: b[3] & 127, snr: sign(b[4]) / 4, match: (b[2] & 128) !== 0 };
    }
    if (kind !== 2) continue;
    const gap = p.tUtc - r.at;
    r.at = p.tUtc;
    if (gap > 1.5 / p.rate && Number.isFinite(gap)) r.gaps = [...r.gaps.slice(-5), gap]; // (under 2 packets apart: not two turns)
    const late = gap > 2.5 * Math.min(...r.gaps);
    if (!late && k > 0 && k === r.want - 1 && data.every((v, i) => v === r.frame[5 * (k - 1) + i])) continue; // the same chunk again
    if (late || (k === 0 ? r.want === 1 : k !== r.want)) { // not the next of this frame: a new one's first, or nothing to go on with
      r.frame = [];
      r.want = 1;
      if (k !== 1) continue;
    }
    r.frame.push(...data);
    r.want++;
    if (k === 0) {
      crsf(r.frame, r.out);
      r.frame = [];
      r.want = 1;
    }
  }
}

export type ElrsLink = {
  id: number; rate: number; colour: number; yours: boolean;
  sticks: number[] | null;  // channels 1-4 of its last stick packet (null: none yet)
  arm: boolean | null;      // channel 5
  sw: (Switch | null)[];    // channels 6..12, each from the last packet that carried it (null: not seen yet)
  txDb: number | null; rxDb: number | null; // dB over the noise, the last second's mean: the transmitter's packets, the receiver's
  telemetry: number;        // the receiver's share of the packets, last 2 s (0..1)
  tlm: Telemetry;           // what the receiver sent back (the last of each kind)
  seen: number;             // %: its packets decoded in the last 2 s (either stream), of those it sent
  decoded: number | null;   // %: bursts as long as its rate's packets that gave a packet, last 2 s (per stream, before the merge; of every link at that rate)
  us: number;               // a packet's airtime
  hopEvery: number;         // packets on a channel before the next
  hops: number[];           // times it came to each of the 80 channels in the 5 s up to its last packet
  last: number;             // its last packet (t_utc)
  quiet: number;            // s since then
  lost: boolean;            // ... over 2 s
};

const SETTLE = 0.1;    // s: once the other stream has scanned this far past a packet's start, its copy of it has come
const SILENT_MS = 500; // a stream with no event for this long (they come every 0.2 s) is not scanning
const LOST = 2, GONE = 60, HOPS = 5; // s without a packet: lost, then off the list; the hops' window
const APART = 0.5;     // s: the most two hosts' clocks may differ (a channel comes back after some 1.3 s at 250 Hz)
type Stream = { tUtc: number; at: number; ev: { tUtc: number; n: [number, number]; missed: [number, number] }[] };
// off: how far its clock is ahead of the hosts' before it (s); heard: its streams' packets of the last 4 s, t on its own
// clock, what: all that is the same in another host's copy
type Host = { off: number; heard: { t: number; what: string }[] };
// (rd: its telemetry's reader; read: the last packet that went to it)
type State = Pick<ElrsLink, 'id' | 'rate' | 'colour' | 'sticks' | 'arm' | 'sw' | 'us'> & { last: number; rd: TelemetryReader; read: number };

// The links in the events of the streams that listen: views A and B (0 and 1), or any number of the Fleet's adapters.
// All link timing is on the first host's UTC clock (the others' times are corrected to it: offset); nowMs (any steady clock, the
// same in every call) only tells how long ago a stream's last event came.
export class ElrsStore {
  private seed: number | null = null;
  private streams = new Map<number, Stream>(); // by slot, from its first event on
  private hosts = new Map<string, Host>();     // the same, by host
  private pk: ElrsPacket[] = [];   // the links' packets, merged: each link's last 5 s
  private wait: ElrsPacket[] = []; // ... those another stream's copy may still replace: not handed out yet
  private byId = new Map<number, State>();
  private subs = new Set<(p: ElrsPacket[]) => void>();

  constructor() {
    this.clear();
  }

  // Forget the links (another look, or a mode that looks for nothing)
  clear() {
    this.streams.clear();
    this.hosts.clear();
    this.pk = [];
    this.wait = [];
    this.byId.clear();
  }

  // The user's own link: the id their binding phrase gives (seedOfPhrase; null: none). The phrase stays with
  // the caller; neither is saved.
  own(seed: number | null) {
    this.seed = seed;
  }
  yours(id: number) {
    return isYours(id, this.seed);
  }

  // The merged packets, each once, when no copy of it can still come (the waterfalls' marks). Returns the
  // function that ends it.
  listen(fn: (p: ElrsPacket[]) => void): () => void {
    this.subs.add(fn);
    return () => this.subs.delete(fn);
  }

  // The streams' clock: how far the scanning has got (the slower of the streams that deliver); with none
  // delivering (stopped) it runs on by the caller's clock, so the links are lost and then go.
  private clock(nowMs: number) {
    const all = [...this.streams.values()], live = all.filter((s) => nowMs - s.at < SILENT_MS);
    if (live.length) return Math.min(...live.map((s) => s.tUtc));
    return Math.max(0, ...all.map((s) => s.tUtc + (nowMs - s.at) / 1000));
  }

  private prune(now: number) {
    for (const [id, l] of this.byId) if (now - l.last > GONE) this.byId.delete(id);
    this.pk = this.pk.filter((p) => p.tUtc >= (this.byId.get(p.id)?.last ?? Infinity) - HOPS);
    for (const s of this.streams.values()) s.ev = s.ev.filter((e) => e.tUtc > now - 2);
  }

  // How far a host's clock is ahead of the hosts' before it (NTP leaves some ms, more than tells two packets apart).
  // The copies of a packet always differ by just that, other pairs by anything: so it is where most differences lie
  // within 0.5 ms. With fewer than 10 there: no change.
  private offset(h: Host) {
    const ref = new Map<string, number[]>(), diff: number[] = [];
    for (const o of this.hosts.values()) {
      if (o === h) break;
      for (const x of o.heard) {
        const l = ref.get(x.what);
        if (l) l.push(x.t - o.off);
        else ref.set(x.what, [x.t - o.off]);
      }
    }
    for (const x of h.heard) for (const t of ref.get(x.what) ?? []) if (Math.abs(x.t - t) < APART) diff.push(x.t - t);
    const d = Float64Array.from(diff).sort();
    let off = h.off, most = 9;
    for (let i = 0, j = 0; j < d.length; j++) {
      while (d[j] - d[i] > 0.0005) i++;
      if (j - i + 1 > most) [off, most] = [d[(i + j) >> 1], j - i + 1];
    }
    return off;
  }

  // host: whose clock the event's times are on ('': this PC)
  add(slot: number, e: ElrsEvent, nowMs: number, host = '') {
    let s = this.streams.get(slot), h = this.hosts.get(host);
    if (!s) this.streams.set(slot, (s = { tUtc: 0, at: -Infinity, ev: [] }));
    if (!h) this.hosts.set(host, (h = { off: 0, heard: [] }));
    h.heard = h.heard.filter((x) => x.t > e.t_utc - 4);
    for (const r of e.packets) h.heard.push({ t: r[1], what: [r[2], r[3], r[5], ...r.slice(8)].join() });
    h.off = this.offset(h);
    s.tUtc = e.t_utc - h.off;
    s.at = nowMs;
    const n: [number, number] = [0, 0];
    for (const r of e.packets) {
      const [t, theirs, mhz, id, rate, ptype, db, us] = r, tUtc = theirs - h.off;
      n[rate === 50 ? 0 : 1]++;
      let l = this.byId.get(id);
      if (!l) {
        const used = new Set([...this.byId.values()].map((x) => x.colour));
        let colour = 0; // the first one free
        while (used.has(colour)) colour++;
        l = { id, rate, colour, sticks: null, arm: null, sw: Array<Switch | null>(7).fill(null), us, last: 0, rd: telemetryReader(), read: -Infinity };
        this.byId.set(id, l);
      }
      const p: ElrsPacket = { slot, t, tUtc, mhz, id, rate, ptype, db, us, colour: l.colour };
      if (ptype === 0 && r.length >= 13) {
        p.ch = r.slice(8, 12) as number[];
        p.sw = r[12];
      }
      if (ptype === 3 && r.length >= 14) p.tlm = r.slice(8, 14);
      if (tUtc >= l.last) { // (the streams' events interleave: an older packet changes nothing)
        Object.assign(l, { last: tUtc, rate, us });
        if (p.ch) {
          const w = switchOf(p.sw!);
          l.sticks = p.ch;
          l.arm = w.arm;
          l.sw[w.ch - 6] = w.value;
        }
      }
      // The same packet again: the same link within half a packet interval. It is the other stream's copy, or
      // a strong burst just outside a span, folded onto the channel 40 MHz away inside it: the stronger stays.
      let i = this.pk.length - 1;
      while (i >= 0 && !(this.pk[i].id === id && Math.abs(this.pk[i].tUtc - tUtc) < 0.5 / rate)) i = this.pk[i].tUtc > tUtc - 1 ? i - 1 : -1;
      if (i < 0) {
        this.pk.push(p);
        this.wait.push(p);
        continue;
      }
      const q = this.pk[i], [keep, drop] = db > q.db ? [p, q] : [q, p];
      if (drop.slot !== keep.slot && drop.mhz === keep.mhz) keep.also = drop.t;
      this.pk[i] = keep;
      const w = this.wait.indexOf(q);
      if (w >= 0) this.wait[w] = keep; // (handed out already: its mark stays where it is)
    }
    s.ev.push({ tUtc: s.tUtc, n, missed: e.missed });
    const done: ElrsPacket[] = [], wait: ElrsPacket[] = [];
    for (const p of this.wait) {
      const passed = [...this.streams].every(([k, o]) => k === p.slot || nowMs - o.at > SILENT_MS || o.tUtc >= p.tUtc + SETTLE);
      (passed ? done : wait).push(p);
    }
    this.wait = wait;
    this.prune(this.clock(nowMs));
    if (done.length) for (const fn of this.subs) fn(done);
  }

  // The links, in the order found
  links(nowMs: number): ElrsLink[] {
    const now = this.clock(nowMs);
    this.prune(now);
    return [...this.byId.values()].sort((a, b) => a.colour - b.colour).map((l) => {
      const hops = Array<number>(80).fill(0), db = [0, 0, 0, 0]; // dB: the transmitter's sum and count, the receiver's
      let all = 0, tlm = 0, at = -1;
      const mine = this.pk.filter((x) => x.id === l.id).sort((a, b) => a.tUtc - b.tUtc);
      // Its telemetry, packet by packet in time order: those whose copy from the other stream has come by now
      // (the two streams' events interleave), so each is read once and none out of turn.
      const due = mine.filter((p) => p.tlm && p.tUtc > l.read && p.tUtc <= now - SETTLE);
      telemetryOf(due, l.rd);
      if (due.length) l.read = due[due.length - 1].tUtc;
      for (const p of mine) {
        const k = Math.round(p.mhz - 2400.4), age = now - p.tUtc;
        if (k !== at && k >= 0 && k < 80) hops[k]++;
        at = k;
        if (age < 0 || age >= 2) continue;
        all++;
        if (p.ptype === 3) tlm++;
        if (age < 1) {
          db[p.ptype === 3 ? 2 : 0] += p.db;
          db[p.ptype === 3 ? 3 : 1]++;
        }
      }
      const r = l.rate === 50 ? 0 : 1;
      let got = 0, missed = 0;
      for (const s of this.streams.values())
        for (const e of s.ev) {
          got += e.n[r];
          missed += e.missed[r];
        }
      const quiet = now - l.last;
      return {
        id: l.id, rate: l.rate, colour: l.colour, yours: this.yours(l.id), sticks: l.sticks, arm: l.arm, sw: l.sw, us: l.us,
        txDb: db[1] ? db[0] / db[1] : null, rxDb: db[3] ? db[2] / db[3] : null, telemetry: all ? tlm / all : 0, tlm: l.rd.out,
        seen: Math.min(100, Math.round((100 * all) / (2 * l.rate))), decoded: got + missed ? Math.round((100 * got) / (got + missed)) : null,
        hopEvery: l.rate === 50 ? 2 : 4, hops, last: l.last, quiet, lost: quiet > LOST,
      };
    });
  }
}
