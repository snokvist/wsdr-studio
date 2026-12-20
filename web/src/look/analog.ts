// SPDX-License-Identifier: GPL-2.0-only
// The analog video transmitters the Fleet's scan has found: from the finder's marks (the "wifi" event's kind A) of
// the adapters that scan, and from their rows, which tell where each was tuned and how strong the signal is.
import type { OtherSignal, Row } from '../protocol';

export type Transmitter = { mhz: number; line: number; db: number | null; age: number; copies: number[] }; // db: over the noise; age: s
type Find = { mhz: number; line: number; at: number; weaker: number; // weaker: a copy its adapter makes is this much so (dB)
  power: number | null; db: number | null };
type Run = { key: string; t: number; centre: number; row: Row | null; gain: number; weaker: number };

const SETTLE = 0.08, LEAD = 0.06; // s: a retune's transient; the finder looks at a step before its first row comes
const TIP = 7; // MHz: the band a mark has goes this far past the sync tip and white
const SPAN = 18; // MHz from the tuned centre: with its tip or white past this the signal is cut, and its frequency wrong
export const SAME = 10; // MHz: marks this close are one transmitter
// A strong transmitter comes back weaker about 40 MHz below and above, in the adapters (measured 36 to 41 MHz off,
// 21 to 38 dB weaker on 8812BUs, 7 to 10 on an MT7921)
// (Raceband channels are 37 MHz apart: a signal there that is not this much weaker is another transmitter)
const COPY = [34, 42];
export const copyDb = (mediaTek: boolean) => (mediaTek ? 5 : 18);
const KEEP_S = 60;
const median = (x: number[]) => [...x].sort((a, b) => a - b)[x.length >> 1];

export class AnalogStore {
  private runs = new Map<number, Run[]>(); // by stream: where it was tuned of late, and that stay's last row
  private found: Find[][] = []; // one list per transmitter, newest last

  clear() {
    this.runs.clear();
    this.found = [];
  }

  // a live row of an adapter that scans; gain: what to take off its levels (dB); weaker: its copyDb
  row(r: Row, gain: number, weaker: number) {
    let runs = this.runs.get(r.slot);
    if (!runs) this.runs.set(r.slot, (runs = []));
    const key = `${r.gen}:${r.step}:${r.pass}`;
    let run = runs.at(-1);
    if (run?.key !== key) {
      runs.push((run = { key, t: r.t, centre: (r.f0 + (r.df * r.bins) / 2) / 1e6, row: null, gain, weaker }));
      if (runs.length > 16) runs.shift();
    }
    if (r.t - run.t >= SETTLE) run.row = r;
  }

  add(stream: number, other: OtherSignal[], now: number) {
    for (const [t, mhz, , kind, , , , , line, lo, hi] of other) {
      if (kind !== 'A' || line === undefined || lo === undefined || hi === undefined) continue;
      const run = this.runs.get(stream)?.findLast((x) => x.t <= t + LEAD);
      if (!run || lo + TIP < run.centre - SPAN || hi - TIP > run.centre + SPAN) continue;
      const f: Find = { mhz, line, at: now, weaker: run.weaker, ...levelAt(run, mhz) };
      const one = this.found.find((x) => Math.abs(freq(x) - mhz) <= SAME);
      if (!one) this.found.push([f]);
      else if (one.push(f) > 9) one.shift();
    }
  }

  // Those marked at least twice, the strongest first, each with the copies of it that were left out
  list(now: number): Transmitter[] {
    this.found = this.found.filter((x) => now - x.at(-1)!.at < KEEP_S * 1e3);
    const all = this.found.filter((x) => x.length > 1).map((x) => {
      const heard = x.filter((f) => f.power !== null);
      const pick = (k: 'power' | 'db') => (heard.length ? median(heard.map((f) => f[k]!)) : null);
      return { mhz: freq(x), line: median(x.map((f) => f.line)), power: pick('power'), db: pick('db'), age: (now - x.at(-1)!.at) / 1e3, weaker: Math.min(...x.map((f) => f.weaker)), copies: [] as number[] };
    }).sort((a, b) => (b.power ?? -Infinity) - (a.power ?? -Infinity));
    const real: typeof all = [];
    for (const x of all) {
      const of = real.find((y) => {
        const off = Math.abs(y.mhz - x.mhz);
        return off >= COPY[0] && off <= COPY[1] && y.power !== null && x.power !== null && y.power - x.power >= x.weaker;
      });
      if (of) of.copies = [...of.copies, x.mhz].sort((a, b) => a - b);
      else real.push(x);
    }
    return real.map(({ power: _, weaker: _w, ...x }) => x);
  }
}

const freq = (x: Find[]) => median(x.map((f) => f.mhz));

// The signal's power in the 8 MHz round it (dB per MHz, gain taken off), and that over the row's noise (its quietest tenth)
function levelAt(run: Run, mhz: number): { power: number | null; db: number | null } {
  const r = run.row;
  if (!r) return { power: null, db: null };
  const at = (f: number) => Math.max(0, Math.min(r.bins, Math.round((f * 1e6 - r.f0) / r.df)));
  const a = at(mhz - 4), b = at(mhz + 4);
  if (b - a < 2) return { power: null, db: null };
  let lin = 0;
  for (let i = a; i < b; i++) lin += 10 ** (r.avg[i] / 10);
  const level = 10 * Math.log10(lin / (b - a)), edge = Math.round(r.bins / 16); // (the span's edges roll off)
  const noise = [...r.avg.subarray(edge, r.bins - edge)].sort((x, y) => x - y)[Math.floor(r.bins / 10)];
  return { power: level + 10 * Math.log10(1e6 / r.df) - run.gain, db: level - noise };
}
