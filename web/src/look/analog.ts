// SPDX-License-Identifier: GPL-2.0-only
// The analog FPV channels the Fleet's scan hears video on, for its channel table (FleetPanel.tsx): from the finder's
// marks (the "wifi" event's kind A) of the adapters that scan, and from their rows, which tell where each was tuned and
// how strong the signal is.
import { FPV_BANDS } from '../fpv';
import type { OtherSignal, Row } from '../protocol';

export type Light = { db: number | null; weak: boolean }; // db: over the noise; weak: far below the strongest one
type Mark = { mhz: number; at: number; power: number | null; db: number | null };
type Run = { key: string; t: number; centre: number; row: Row | null; gain: number };

const SETTLE = 0.08, LEAD = 0.06; // s: a retune's transient; the finder looks at a step before its first row comes
const TIP = 7; // MHz: the band a mark has goes this far past the sync tip and white
const SPAN = 18; // MHz from the tuned centre: with its tip or white past this the signal is cut, and its frequency wrong
const NEAR = 3; // MHz: the picture shifts a signal's mean by a MHz or two
// An adapter also hears a strong transmitter at wrong places, weaker: about 40 MHz off (7 to 10 dB on an MT7921, 21 to
// 38 on 8812BUs) and mirrored about its tuned centre (24 to 42 dB). So what is this far below the strongest is weak.
const WEAK_DB = 5;
const KEEP_S = 15; // (a pass with the low band takes 7 s on one adapter)
const CHANNELS = [...new Set(Object.values(FPV_BANDS).flat())];

export class AnalogStore {
  private runs = new Map<number, Run[]>(); // by stream: where it was tuned of late, and that stay's last row
  private marks: Mark[] = [];

  clear() {
    this.runs.clear();
    this.marks = [];
  }

  // a live row of an adapter that scans; gain: what to take off its levels (dB)
  row(r: Row, gain: number) {
    let runs = this.runs.get(r.slot);
    if (!runs) this.runs.set(r.slot, (runs = []));
    const key = `${r.gen}:${r.step}:${r.pass}`;
    let run = runs.at(-1);
    if (run?.key !== key) {
      runs.push((run = { key, t: r.t, centre: (r.f0 + (r.df * r.bins) / 2) / 1e6, row: null, gain }));
      if (runs.length > 16) runs.shift();
    }
    if (r.t - run.t >= SETTLE) run.row = r;
  }

  add(stream: number, other: OtherSignal[], now: number) {
    for (const [t, mhz, , kind, , , , , , lo, hi] of other) {
      if (kind !== 'A' || lo === undefined || hi === undefined) continue;
      const run = this.runs.get(stream)?.findLast((x) => x.t <= t + LEAD);
      if (!run || lo + TIP < run.centre - SPAN || hi - TIP > run.centre + SPAN) continue;
      this.marks.push({ mhz, at: now, ...levelAt(run, mhz) });
    }
  }

  // The channels with video on them lately, by their MHz
  lit(now: number): Map<number, Light> {
    this.marks = this.marks.filter((m) => now - m.at < KEEP_S * 1e3);
    const best = Math.max(...this.marks.map((m) => m.power ?? -Infinity));
    return new Map(CHANNELS.flatMap((ch): [number, Light][] => {
      const here = this.marks.filter((m) => Math.abs(m.mhz - ch) <= NEAR).sort((a, b) => (b.power ?? -Infinity) - (a.power ?? -Infinity))[0];
      return here ? [[ch, { db: here.db, weak: (here.power ?? -Infinity) < best - WEAK_DB }]] : [];
    }));
  }
}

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
