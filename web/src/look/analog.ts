// SPDX-License-Identifier: GPL-2.0-only
// The analog FPV channels the Fleet's scan hears video on, for its channel table (FleetPanel.tsx): from the finder's
// marks (the "wifi" event's kind A) of the adapters that scan, and from their rows, which tell where each was tuned and
// how strong the signal is.
import { FPV_BANDS } from '../fpv';
import type { OtherSignal, Row } from '../protocol';

type Mark = { mhz: number; at: number; power: number; scale: string }; // scale: power compares with that of the same one
type Run = { key: string; t: number; centre: number; row: Row | null; gain: number; scale: string };

const SETTLE = 0.08, LEAD = 0.06; // s: a retune's transient; the finder looks at a step before its first row comes
const TIP = 7; // MHz: the band a mark has goes this far past the sync tip and white
const SPAN = 18; // MHz from the tuned centre: with its tip or white past this the signal is cut, and its frequency wrong
const NEAR = 3; // MHz: the picture shifts a signal's mean by a MHz or two
// An adapter also hears a strong transmitter at wrong places, weaker: about 40 MHz off (7 to 10 dB on an MT7921, 21 to
// 38 on 8812BUs) and mirrored about its tuned centre (24 to 42 dB). So what is this far below the strongest is weak.
const WEAK_DB = 5;
const CHANNELS = Object.values(FPV_BANDS).flat();

export class AnalogStore {
  private runs = new Map<number, Run[]>(); // by stream: where it was tuned of late, and that stay's last row
  private marks: Mark[] = [];
  keep = 15; // s a mark lasts: two passes at least

  clear() {
    this.runs.clear();
    this.marks = [];
  }

  // a live row of an adapter that scans; gain: what to take off its levels (dB); scale: which adapters' levels compare
  row(r: Row, gain: number, scale: string) {
    let runs = this.runs.get(r.slot);
    if (!runs) this.runs.set(r.slot, (runs = []));
    const key = `${r.gen}:${r.step}:${r.pass}`;
    let run = runs.at(-1);
    if (run?.key !== key) {
      runs.push((run = { key, t: r.t, centre: (r.f0 + (r.df * r.bins) / 2) / 1e6, row: null, gain, scale }));
      if (runs.length > 16) runs.shift();
    }
    if (r.t - run.t >= SETTLE) run.row = r;
  }

  add(stream: number, other: OtherSignal[], now: number) {
    for (const [t, mhz, , kind, , , , , , lo, hi] of other) {
      if (kind !== 'A' || lo === undefined || hi === undefined) continue;
      const run = this.runs.get(stream)?.findLast((x) => x.t <= t + LEAD);
      if (!run || lo + TIP < run.centre - SPAN || hi - TIP > run.centre + SPAN) continue;
      this.marks.push({ mhz, at: now, power: powerAt(run, mhz), scale: run.scale });
    }
  }

  // The channels with video on them lately, by their MHz; true: far weaker than the strongest. Of channels a few MHz
  // apart (A4 5805, R5 5806, B5 5809) only the one nearest what was heard is lit
  lit(now: number): Map<number, boolean> {
    this.marks = this.marks.filter((m) => now - m.at < this.keep * 1e3);
    const best = new Map<string, number>();
    for (const m of this.marks) best.set(m.scale, Math.max(m.power, best.get(m.scale) ?? -Infinity));
    return new Map(CHANNELS.flatMap((ch): [number, boolean][] => {
      const here = this.marks.filter((m) => Math.abs(m.mhz - ch) <= NEAR), known = here.filter((m) => m.power > -Infinity);
      if (!here.length) return [];
      const mean = here.reduce((s, m) => s + m.mhz, 0) / here.length;
      if (CHANNELS.some((c) => Math.abs(c - mean) < Math.abs(ch - mean))) return [];
      return [[ch, known.length > 0 && known.every((m) => m.power < best.get(m.scale)! - WEAK_DB)]];
    }));
  }
}

// The signal's power in the 8 MHz round it (dB per MHz, gain taken off); -Infinity: not known
function powerAt({ row: r, gain }: Run, mhz: number): number {
  if (!r) return -Infinity;
  const at = (f: number) => Math.max(0, Math.min(r.bins, Math.round((f * 1e6 - r.f0) / r.df)));
  const a = at(mhz - 4), b = at(mhz + 4);
  let lin = 0;
  for (let i = a; i < b; i++) lin += 10 ** (r.avg[i] / 10);
  return 10 * Math.log10((lin / Math.max(1, b - a) / r.df) * 1e6) - gain;
}
