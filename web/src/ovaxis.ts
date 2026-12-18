// SPDX-License-Identifier: GPL-2.0-only
// The overview's frequency axis (Overview.tsx): it covers only what runs. Per band the radio tunes (2.4
// GHz, 5080-5925 and 5925-6460 MHz: bands.ts), from the lowest to the highest MHz heard or planned there, each MHz the
// same width (a part of it not swept shows as such); between two bands a short break. All in MHz.
import { RANGES } from './bands';

export const BANDS: [number, number][] = [RANGES['2.4'].edge, RANGES['5'].edge, RANGES['6'].edge].map(([a, b]) => [a / 1e6, b / 1e6]);
export const BREAK = 0.012; // the break between two parts: a share of the width
const SNAP = 10; // an extent's ends go out to whole 10 MHz (the axis stays put while a sweep fills its range)

export type Part = { a: number; b: number; x0: number; x1: number }; // MHz a..b drawn over x0..x1 (0..1)
export type Axis = {
  parts: Part[]; sc: number; // the share of the width per MHz
  cells: Int32Array; // every MHz cell on it (its lower edge), part by part
  X: (f: number) => number; // 0..1 (out of every part: the nearest end)
  fAt: (x: number) => number | null; // the MHz cell x is in: its lower edge, a..b-1 (null: in a break)
  partOf: (f: number) => Part | undefined;
};

export function makeAxis(ranges: [number, number][]): Axis {
  const rs = ranges.length ? ranges : [BANDS[1]];
  const tot = rs.reduce((s, [a, b]) => s + (b - a), 0), sc = (1 - BREAK * (rs.length - 1)) / tot;
  let pos = 0;
  const parts = rs.map(([a, b]) => {
    const p = { a, b, x0: pos, x1: pos + (b - a) * sc };
    pos = p.x1 + BREAK;
    return p;
  });
  const partOf = (f: number) => parts.find((p) => f >= p.a && f <= p.b);
  const X = (f: number) => {
    const p = partOf(f) ?? parts.find((q) => f < q.a) ?? parts[parts.length - 1];
    return p.x0 + (Math.min(p.b, Math.max(p.a, f)) - p.a) * sc;
  };
  const fAt = (x: number) => {
    const p = parts.find((q) => x >= q.x0 && x <= q.x1);
    return p ? Math.min(p.b - 1, Math.floor(p.a + (x - p.x0) / sc + 1e-9)) : null; // (1e-9: an edge on its cell)
  };
  const cells = Int32Array.from(parts.flatMap((p) => Array.from({ length: p.b - p.a }, (_, i) => p.a + i)));
  return { parts, sc, cells, X, fAt, partOf };
}

// The axis' ranges for spans heard or planned (MHz): per band, their extent there, its ends out to whole
// 10 MHz and within the band. Nothing anywhere: [] (makeAxis shows 5 GHz).
export function coverage(spans: [number, number][]): [number, number][] {
  const out: [number, number][] = [];
  for (const [ba, bb] of BANDS) {
    let lo = Infinity, hi = -Infinity;
    for (const [a, b] of spans)
      if (b > ba && a < bb) {
        lo = Math.min(lo, Math.max(ba, a));
        hi = Math.max(hi, Math.min(bb, b));
      }
    if (lo < hi) out.push([Math.max(ba, Math.floor(lo / SNAP) * SNAP), Math.min(bb, Math.ceil(hi / SNAP) * SNAP)]);
  }
  return out;
}

export const sameRanges = (a: [number, number][], b: [number, number][]) =>
  a.length === b.length && a.every(([x, y], i) => x === b[i][0] && y === b[i][1]);
