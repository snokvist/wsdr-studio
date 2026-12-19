// SPDX-License-Identifier: GPL-2.0-only
// The overview's frequency axis (Overview.tsx): it covers only what runs. Per band the radio tunes (2.4
// GHz, 5080-5925 and 5925-6460 MHz: bands.ts), from the lowest to the highest MHz heard or planned there, each MHz the
// same width (a part of it not swept shows as such); between two bands a short break. All in MHz.
import { RANGES } from './bands';

export const BANDS: [number, number][] = [RANGES['2.4'].edge, RANGES['5'].edge, RANGES['6'].edge].map(([a, b]) => [a / 1e6, b / 1e6]);
export const BREAK = 0.012; // the break between two parts: a share of the width
const SNAP = 10; // an extent's ends go out to whole 10 MHz (the axis stays put while a sweep fills its range)

// The cells the overview keeps what it hears in: n of `cell` MHz from lo up. All bands in 1 MHz cells; one narrow
// part in finer ones (a power of two, at most `most` of them, none finer than a bin: bin, MHz).
export type Grid = { lo: number; n: number; cell: number };
export const WIDE: Grid = { lo: BANDS[0][0], n: BANDS[BANDS.length - 1][1] - BANDS[0][0], cell: 1 };
export function gridFor(ranges: [number, number][], bin: number, most: number): Grid {
  if (ranges.length !== 1) return WIDE;
  const [a, b] = ranges[0];
  let cell = 1;
  while ((2 * (b - a)) / cell <= most && cell / 2 >= bin) cell /= 2;
  return cell === 1 ? WIDE : { lo: a, n: (b - a) / cell, cell };
}
// Values of one grid on another, into out (a cell that covers none keeps its own): the highest of those a cell
// covers; levels (dB per MHz): their mean power, as ingestRow's.
export function regrid<T extends Float32Array | Float64Array>(v: T, from: Grid, to: Grid, out: T, levels = false): T {
  const r = to.cell / from.cell, o = (to.lo - from.lo) / from.cell;
  for (let k = 0; k < to.n; k++) {
    let top = -Infinity, lin = 0, cnt = 0;
    for (let j = Math.max(0, Math.floor(o + k * r)); j < Math.min(from.n, o + (k + 1) * r); j++) {
      if (Number.isNaN(v[j])) continue;
      top = Math.max(top, v[j]);
      if (levels) lin += 10 ** (v[j] / 10);
      cnt++;
    }
    if (cnt) out[k] = levels && cnt > 1 ? 10 * Math.log10(lin / cnt) : top;
  }
  return out;
}

export type Part = { a: number; b: number; x0: number; x1: number }; // MHz a..b drawn over x0..x1 (0..1)
export type Axis = {
  ranges: [number, number][]; // as given ([]: nothing runs, 5 GHz shows)
  parts: Part[]; sc: number; // the share of the width per MHz
  cell: number; cells: Float64Array; // the cells' width, and every cell on it (its lower edge), part by part
  X: (f: number) => number; // 0..1 (out of every part: the nearest end)
  fAt: (x: number) => number | null; // the cell x is in: its lower edge (null: in a break)
  partOf: (f: number) => Part | undefined;
};

export function makeAxis(ranges: [number, number][], cell = 1): Axis {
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
    return p ? Math.min(p.b - cell, Math.floor((p.a + (x - p.x0) / sc) / cell + 1e-9) * cell) : null; // (1e-9: an edge on its cell)
  };
  const cells = Float64Array.from(parts.flatMap((p) => Array.from({ length: (p.b - p.a) / cell }, (_, i) => p.a + i * cell)));
  return { ranges, parts, sc, cell, cells, X, fAt, partOf };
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
