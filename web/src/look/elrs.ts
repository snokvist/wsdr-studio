// SPDX-License-Identifier: GPL-2.0-only
// ExpressLRS (Look for: ELRS): from the backend's "elrs" events (src/engine.cpp: the packets decoded in one
// stream's samples, every 0.2 s) to the links on the air. The two views' streams are merged (a packet both
// adapters decoded counts once), and each link keeps its sticks, switches, levels and hop channels. No React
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

// A packet as an event carries it: its start (s) on the rows' clock, the same on the UTC clock both adapters
// share, its channel (MHz: 2400.4 + k, k = 0..79), its link's id, the link's rate (Hz), its type (0 sticks,
// 1 data, 2 sync, 3 telemetry: the receiver's; the rest are the transmitter's), dB over its channel's noise
// floor, airtime (us); a stick packet adds channels 1-4 (0..1023) and its switch byte.
export type ElrsRaw = [t: number, tUtc: number, mhz: number, id: number, rate: number, ptype: number, db: number, us: number,
  ch1?: number, ch2?: number, ch3?: number, ch4?: number, sw?: number];
// t_utc: the stream's samples are scanned up to here (its clock); missed: bursts as long as a 50 / 250 Hz
// packet that gave none, since the stream's last event
export type ElrsEvent = { t_utc: number; channels: number; packets: ElrsRaw[]; missed: [number, number] };
// A packet after the merge. slot: the stream it is from (the stronger copy's); also: the other stream decoded
// it too, on the same channel: its start on that stream's rows (a mark in both views); colour: its link's.
export type ElrsPacket = {
  slot: number; t: number; tUtc: number; mhz: number; id: number; rate: number; ptype: number; db: number; us: number;
  ch?: number[]; sw?: number; also?: number; colour: number;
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

export type ElrsLink = {
  id: number; rate: number; colour: number; yours: boolean;
  sticks: number[] | null;  // channels 1-4 of its last stick packet (null: none yet)
  arm: boolean | null;      // channel 5
  sw: (Switch | null)[];    // channels 6..12, each from the last packet that carried it (null: not seen yet)
  txDb: number | null; rxDb: number | null; // dB over the noise, the last second's mean: the transmitter's packets, the receiver's
  telemetry: number;        // the receiver's share of the packets, last 2 s (0..1)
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
type Stream = { tUtc: number; at: number; ev: { tUtc: number; n: [number, number]; missed: [number, number] }[] };
type State = Pick<ElrsLink, 'id' | 'rate' | 'colour' | 'sticks' | 'arm' | 'sw' | 'us'> & { last: number };

// The links in the events of streams 0 and 1 (views A and B). All link timing is on the events' UTC clock;
// nowMs (any steady clock, the same in every call) only tells how long ago a stream's last event came.
export class ElrsStore {
  private seed: number | null = null;
  private streams: Stream[] = [];
  private pk: ElrsPacket[] = [];   // the links' packets, merged: each link's last 5 s
  private wait: ElrsPacket[] = []; // ... those the other stream's copy may still replace: not handed out yet
  private byId = new Map<number, State>();
  private subs = new Set<(p: ElrsPacket[]) => void>();

  constructor() {
    this.clear();
  }

  // Forget the links (another look, or a mode that looks for nothing)
  clear() {
    this.streams = [0, 1].map(() => ({ tUtc: 0, at: -Infinity, ev: [] }));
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
    const live = this.streams.filter((s) => nowMs - s.at < SILENT_MS);
    if (live.length) return Math.min(...live.map((s) => s.tUtc));
    return Math.max(0, ...this.streams.filter((s) => Number.isFinite(s.at)).map((s) => s.tUtc + (nowMs - s.at) / 1000));
  }

  private prune(now: number) {
    for (const [id, l] of this.byId) if (now - l.last > GONE) this.byId.delete(id);
    this.pk = this.pk.filter((p) => p.tUtc >= (this.byId.get(p.id)?.last ?? Infinity) - HOPS);
    for (const s of this.streams) s.ev = s.ev.filter((e) => e.tUtc > now - 2);
  }

  add(slot: number, e: ElrsEvent, nowMs: number) {
    const s = this.streams[slot];
    if (!s) return;
    s.tUtc = e.t_utc;
    s.at = nowMs;
    const n: [number, number] = [0, 0];
    for (const r of e.packets) {
      const [t, tUtc, mhz, id, rate, ptype, db, us] = r;
      n[rate === 50 ? 0 : 1]++;
      let l = this.byId.get(id);
      if (!l) {
        const used = new Set([...this.byId.values()].map((x) => x.colour));
        let colour = 0; // the first one free
        while (used.has(colour)) colour++;
        l = { id, rate, colour, sticks: null, arm: null, sw: Array<Switch | null>(7).fill(null), us, last: 0 };
        this.byId.set(id, l);
      }
      const p: ElrsPacket = { slot, t, tUtc, mhz, id, rate, ptype, db, us, colour: l.colour };
      if (ptype === 0 && r.length >= 13) {
        p.ch = r.slice(8, 12) as number[];
        p.sw = r[12];
      }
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
    s.ev.push({ tUtc: e.t_utc, n, missed: e.missed });
    const done: ElrsPacket[] = [], wait: ElrsPacket[] = [];
    for (const p of this.wait) {
      const o = this.streams[p.slot ^ 1];
      (nowMs - o.at > SILENT_MS || o.tUtc >= p.tUtc + SETTLE ? done : wait).push(p);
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
      for (const p of this.pk.filter((x) => x.id === l.id).sort((a, b) => a.tUtc - b.tUtc)) {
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
      for (const s of this.streams)
        for (const e of s.ev) {
          got += e.n[r];
          missed += e.missed[r];
        }
      const quiet = now - l.last;
      return {
        id: l.id, rate: l.rate, colour: l.colour, yours: this.yours(l.id), sticks: l.sticks, arm: l.arm, sw: l.sw, us: l.us,
        txDb: db[1] ? db[0] / db[1] : null, rxDb: db[3] ? db[2] / db[3] : null, telemetry: all ? tlm / all : 0,
        seen: Math.min(100, Math.round((100 * all) / (2 * l.rate))), decoded: got + missed ? Math.round((100 * got) / (got + missed)) : null,
        hopEvery: l.rate === 50 ? 2 : 4, hops, last: l.last, quiet, lost: quiet > LOST,
      };
    });
  }
}
