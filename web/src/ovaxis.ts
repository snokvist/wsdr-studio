// SPDX-License-Identifier: GPL-2.0-only
// The overview's frequency axis (Overview.tsx): it covers only what runs. Per band the radio tunes (2.4
// GHz, 5080-5925 and 5925-6460 MHz: bands.ts), from the lowest to the highest MHz tuned to or planned there (a part of it
// not swept shows as such); between two bands a short break. 2.4 GHz is narrow: beside another band
// it has at least MIN24 of the width. All in MHz.
import { RANGES } from './bands';

export const BANDS: [number, number][] = [RANGES['2.4'].edge, RANGES['5'].edge, RANGES['6'].edge].map(([a, b]) => [a / 1e6, b / 1e6]);
export const BREAK = 0.012; // the break between two parts: a share of the width
const MIN24 = 0.25;
const SNAP = 10; // an extent's ends go out to whole 10 MHz (the axis stays put while a sweep fills its range)

export const is24 = (f: number) => f < 3000;

// The cells the overview keeps what it hears in: those of the ranges that run, part by part. A cell is a power of two of a
// MHz wide: the finest with at most `most` cells over 2.4 GHz, and as many again over the rest, but no finer than a bin
// (bin: its width, MHz). f: each cell's lower edge, rising; w: its width.
export type Grid = { parts: { a: number; b: number; cell: number; off: number }[]; n: number; f: Float64Array; w: Float64Array };
export function gridFor(ranges: [number, number][], bin: number, most: number): Grid {
  const f: number[] = [], w: number[] = [];
  const parts = ranges.map(([a, b]) => {
    const tot = ranges.reduce((s, r) => s + (is24(r[0]) === is24(a) ? r[1] - r[0] : 0), 0), off = f.length;
    let cell = 1;
    while ((2 * tot) / cell <= most && cell / 2 >= bin) cell /= 2;
    for (let x = a; x < b; x += cell) {
      f.push(x);
      w.push(cell);
    }
    return { a, b, cell, off };
  });
  return { parts, n: f.length, f: Float64Array.from(f), w: Float64Array.from(w) };
}
// The cell MHz f is in (-1: none)
export function cellAt(g: Grid, f: number): number {
  for (const p of g.parts) if (f >= p.a && f < p.b) return p.off + Math.floor((f - p.a) / p.cell);
  return -1;
}
// Values of one grid on another, into out (a cell that covers none keeps its own): the highest of those a cell
// covers; levels (dB per MHz): their mean power, as ingestRow's.
export function regrid<T extends Float32Array | Float64Array>(v: T, from: Grid, to: Grid, out: T, levels = false): T {
  let j = 0;
  for (let k = 0; k < to.n; k++) {
    let top = -Infinity, lin = 0, cnt = 0;
    while (j < from.n && from.f[j] + from.w[j] <= to.f[k]) j++;
    for (let i = j; i < from.n && from.f[i] < to.f[k] + to.w[k]; i++) {
      if (Number.isNaN(v[i])) continue;
      top = Math.max(top, v[i]);
      if (levels) lin += 10 ** (v[i] / 10);
      cnt++;
    }
    if (cnt) out[k] = levels && cnt > 1 ? 10 * Math.log10(lin / cnt) : top;
  }
  return out;
}

// What a switch hides: nothing, 2.4 GHz, or 5 and 6 GHz. It is ignored while nothing is tuned to the other, so something
// always shows. Before anything has run: 2.4 and 5 GHz.
export type Hide = '' | '2.4' | '5';
export function visible(ranges: [number, number][], hide: Hide): [number, number][] {
  const out = ranges.filter(([a]) => !hide || is24(a) === (hide === '5'));
  return out.length ? out : ranges.length ? ranges : [BANDS[0], BANDS[1]];
}

export type Part = { a: number; b: number; x0: number; x1: number; sc: number }; // MHz a..b drawn over x0..x1 (0..1); sc: the width of one
export type Axis = {
  ranges: [number, number][];
  parts: Part[];
  X: (f: number) => number; // 0..1 (out of every part: the nearest end)
  fAt: (x: number) => number | null; // (null: in a break)
  partOf: (f: number) => Part | undefined;
};

export function makeAxis(ranges: [number, number][]): Axis {
  const sum = (of: [number, number][]) => of.reduce((s, [a, b]) => s + (b - a), 0);
  const tot = sum(ranges), low = sum(ranges.filter(([a]) => is24(a))), room = 1 - BREAK * (ranges.length - 1);
  const share = low && low < tot ? Math.max(MIN24, low / tot) : low / tot; // 2.4 GHz's
  let pos = 0;
  const parts = ranges.map(([a, b]) => {
    const sc = room * (is24(a) ? share / low : (1 - share) / (tot - low)), p = { a, b, x0: pos, x1: pos + (b - a) * sc, sc };
    pos = p.x1 + BREAK;
    return p;
  });
  const partOf = (f: number) => parts.find((p) => f >= p.a && f <= p.b);
  const X = (f: number) => {
    const p = partOf(f) ?? parts.find((q) => f < q.a) ?? parts[parts.length - 1];
    return p.x0 + (Math.min(p.b, Math.max(p.a, f)) - p.a) * p.sc;
  };
  const fAt = (x: number) => {
    const p = parts.find((q) => x >= q.x0 && x <= q.x1);
    return p ? p.a + (x - p.x0) / p.sc : null;
  };
  return { ranges, parts, X, fAt, partOf };
}

// The ranges for spans tuned to or planned (MHz): per band, their extent there, its ends out to whole
// 10 MHz and within the band. Nothing anywhere: [].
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
