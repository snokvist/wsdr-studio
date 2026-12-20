// SPDX-License-Identifier: GPL-2.0-only
// What each adapter has heard, per MHz of a range: the Fleet view's model (BandView.tsx) and the overview's
// (Overview.tsx). Built from every live row of a stream (a sweeping adapter's part moves with it, a staring
// one's updates at its row rate; the first 80 ms after a retune are left out, as the server's step rows
// do): each adapter keeps the newest value of each MHz, smoothed across rows like the other views'
// average, and when it was heard, and a floating peak of each MHz (the peak detector's, held, sinking
// PEAK_DB_S while heard, as the Single view's peak trace; a swept part holds while its adapter is
// elsewhere). A MHz's value is the power in that MHz (its bins summed, so adapters with other bin widths
// agree) with the adapter's fixed gain taken off: dB per MHz at the input, comparable between adapters to
// within their calibration (not done: a few dB between units). With AGC on the gain is unknown and stays in.
import type { Band } from './channels';
import type { Look, Rate, Row } from './protocol';
import { chipNotchHalf, jaguar3, mtCard, rateOf } from './util';

export const COLOURS = ['#e6b450', '#59c2ff', '#aad94c', '#f07178', '#d2a6ff', '#95e6cb', '#ffb454', '#ff8f40'];
export const EDGE = 0.4375; // the share of a step's span each side of its centre that is kept (its edges roll off)
const SETTLE_MS = 80; // a retune's transient (the server's StepHold.kSettle_s)
// How fast a held peak sinks while its MHz is heard (the Single view's: 0.4 dB a row at 25 rows/s); it
// sinks by the time between rows, at most ROW_MAX_MS a row (a revisit is one row, not the time away)
export const PEAK_DB_S = 10;
const ROW_MAX_MS = 100;

// An adapter that sweeps (or may): stream at this hub, who it is, and what it has heard.
export type Station = {
  stream: number; label: string; detail: string; mac: string; open: boolean;
  name: string; // short: its node's name, else the end of its MAC (two of a kind told apart)
  bands: Band[]; // what its front end receives (caps; the 8812EU: 5 GHz only)
  mt: number; // a MediaTek card's pid, 0 for the others: levels compare only within one of these
  key: string; // this PC's adapter: its bus-port ('' on a node)
  node: string; // the node it is on ('' on this PC)
  detached: boolean; // its adapter left (it is on no node now)
  val: Float32Array; at: Float64Array; // per MHz of the range: newest dB (NaN: never) and when (ms since the epoch)
  last: number; sweeping: boolean; gain: number; // dB taken off (its fixed gain; 0 with AGC)
  // the last row's capture time (UTC s, the station's own clock), first bin and antenna: the other
  // antenna's row of the same samples matches the first two, not the third
  rowT: number; rowF0: number; rowPath: number; lastWhen: number;
  prev: Float32Array; // per MHz: the smoothed value before this row's samples (the other antenna's row starts from it too)
  pk: Float32Array; // per MHz: the floating peak
  run: string; runAt: number; // the run (gen:step) of the last row and when it started (ms): a retune starts a new one
  fs: number; // its span now (Hz; 0 unknown)
  df: number; // its last row's bin width (Hz; 0: none yet)
  gainSet: string; // its gain setting as set ('AGC' or 'N dB'; '' unknown): levels compare only at the same one
  cu: boolean; usb3: boolean; shipUs: number; // 8822C / 8822E (a centre notch in its gapped spans); its link (caps)
  look?: Look; // what its samples are searched for (settings)
  centre: number; // its span's centre now (Hz; 0 unknown)
  widest: number; // its widest span without gaps (Hz; caps)
  // % of its banks its host had no time for, smoothed over some seconds; and the totals it is made of: the search's
  // (elrs event; undefined: none yet), and at the last status the banks and those lost
  skipped: number; dropped?: number; was: { banks: number; lost: number } | null;
  light?: boolean; // its rows come from a share of the samples (settings; undefined: it can't be changed)
  gapped: boolean; // its last row was a gapped capture (takes its span in short slices)
  spanLo: number; spanHi: number; // where its last row's kept part is (Hz): where a sweep is now
};

export function newStation(stream: number, n: number): Station {
  return {
    stream, label: `stream ${stream}`, name: `#${stream}`, detail: '', mac: '', key: '', open: false, bands: ['2.4', '5'], mt: 0,
    val: new Float32Array(n).fill(NaN), at: new Float64Array(n), last: 0, sweeping: false, gain: 0,
    rowT: NaN, rowF0: NaN, rowPath: -1, lastWhen: 0, prev: new Float32Array(n).fill(NaN), pk: new Float32Array(n).fill(NaN),
    run: '', runAt: 0, fs: 0, df: 0, centre: 0, widest: 0, skipped: 0, was: null, gainSet: '', cu: false, usb3: false, shipUs: 0, node: '', detached: false, gapped: false, spanLo: 0, spanHi: 0,
  };
}

// Levels of an MT7922 or MT7921 and another receiver do not compare (docs/MULTISTATION.md)
export const levelsCompare = (a: Station, b: Station) => a.mt === b.mt;

// How long an adapter's sweep takes to come back (revisit, ms; 0: not sweeping). The server's sweeps number their
// passes. The app's Sweep retunes step by step: there it is the time until it makes the same hop, from one centre to
// the next, again (a view tuned away and back by hand makes the hops the other way round). A new hop, or none for
// STAY_MS (it stays, or was stopped): no sweep.
export type Pass = {
  pass: number; at: number; revisit: number; // at: this pass, or on this centre, since
  c: number; hops: Map<string, number>; // the app's: the centre (MHz), when each hop was last made
};
export const newPass = (): Pass => ({ pass: -1, at: 0, revisit: 0, c: 0, hops: new Map() });
const STAY_MS = 5000;
export function trackPass(p: Pass, r: Row, now: number) {
  if (r.step >= 0) {
    if (r.pass === p.pass) return;
    p.revisit = p.pass < 0 ? 0 : p.revisit ? 0.7 * p.revisit + 0.3 * (now - p.at) : now - p.at;
    [p.pass, p.at] = [r.pass, now];
    return;
  }
  if (p.pass >= 0 || now - p.at > STAY_MS) {
    [p.pass, p.revisit] = [-1, 0];
    p.hops.clear();
  }
  const c = Math.round((r.f0 + (r.df * r.bins) / 2) / 1e6);
  if (c === p.c) return;
  const hop = `${p.c}>${c}`;
  p.revisit = now - (p.hops.get(hop) ?? now);
  p.hops.set(hop, now);
  [p.c, p.at] = [c, now];
}

// A new range: nothing heard yet on it.
export function clearStation(s: Station, n: number) {
  s.val = new Float32Array(n).fill(NaN);
  s.prev = new Float32Array(n).fill(NaN);
  s.pk = new Float32Array(n).fill(NaN);
  s.at = new Float64Array(n);
}

// A live row into its station's cells. cellOf gives the cell a frequency (Hz) is in, -1 for none; it must rise with the
// frequency. A value is dB per MHz whatever the cell's width (1 MHz in the Fleet view, finer in the overview). smooth: the average's smoothing (0..1).
// The cells it wrote, k0..k1 (k0 > k1: none); null: the row was left out (a retune's transient).
export function ingestRow(s: Station, r: Row, cellOf: (f: number) => number, smooth: number): { k0: number; k1: number } | null {
  const fs = r.bins * r.df, c = r.f0 + r.df * (r.bins / 2);
  // the other antenna's row of the same samples (one bank's rows all share tUtc: the antenna tells)
  const same = r.tUtc === s.rowT && r.f0 === s.rowF0 && r.path !== s.rowPath;
  // ages are on this page's clock, from when the row came (a node's own clock may be off)
  const when = same ? s.lastWhen : Date.now();
  s.lastWhen = when;
  // a new run (a retune: a sweep step, a set): its first rows carry the transient
  const run = `${r.gen}:${r.step}`;
  if (run !== s.run) {
    s.run = run;
    s.runAt = when;
  }
  s.last = Date.now();
  s.gapped = !!r.gapped;
  s.df = r.df;
  // (a gapped run's banks are separate captures, each taken after the restart that retuned it: a short
  // step's only row, which a slow node sends once per step, must not be dropped as the transient)
  if (!r.gapped && when - s.runAt < SETTLE_MS) return null;
  s.spanLo = c - EDGE * fs;
  s.spanHi = c + EDGE * fs;
  // the MHz cells this row covers: the mean linear power of its bins there (average and peak
  // detector), times bins per MHz (a cell the kept part covers only partly counts as whole), in
  // dB, less the gain
  // (bins run up in frequency, so a row's cells come in order: one running sum, no map)
  const perMhz = 10 * Math.log10(1e6 / r.df);
  let k = -1, lin = 0, linPk = 0, cnt = 0, k0 = Infinity, k1 = -1;
  const put = () => {
    if (!cnt) return;
    k0 = Math.min(k0, k);
    k1 = Math.max(k1, k);
    const raw = 10 * Math.log10(lin / cnt) + perMhz - s.gain, rawPk = 10 * Math.log10(linPk / cnt) + perMhz - s.gain;
    const pair = same && s.at[k] === when; // (the other antenna's row of the same samples)
    const sink = pair ? 0 : (PEAK_DB_S * Math.min(ROW_MAX_MS, Math.max(0, when - s.at[k]))) / 1000;
    if (!(s.pk[k] - sink >= rawPk)) s.pk[k] = rawPk;
    else s.pk[k] -= sink;
    if (!pair) {
      // this run's earlier value (heard since the retune): smoothing goes on from it; else it starts here
      s.prev[k] = s.at[k] >= s.runAt ? s.val[k] : NaN;
      s.val[k] = NaN;
      s.at[k] = when;
    }
    const v = Number.isFinite(s.prev[k]) ? smooth * s.prev[k] + (1 - smooth) * raw : raw;
    if (!(s.val[k] >= v)) s.val[k] = v; // (both antennas: the max)
  };
  // (an 8822C's gapped span has a notch at its centre, which the Single view shades: left out, so a
  // sweep of such steps does not put a dip in every step)
  const notch = chipNotchHalf(s.cu, r, fs);
  for (let i = 0; i < r.bins; i++) {
    const f = r.f0 + i * r.df;
    if (Math.abs(f - c) > EDGE * fs || Math.abs(f - c) < notch) continue;
    const kk = cellOf(f);
    if (kk < 0 || !Number.isFinite(r.avg[i]) || !Number.isFinite(r.max[i])) continue;
    if (kk !== k) {
      put();
      lin = linPk = cnt = 0;
      k = kk;
    }
    lin += 10 ** (r.avg[i] / 10);
    linPk += 10 ** (r.max[i] / 10);
    cnt++;
  }
  put();
  s.rowT = r.tUtc;
  s.rowF0 = r.f0;
  s.rowPath = r.path;
  return { k0, k1 };
}

// A stream's caps, settings or status event into its station (others: nothing).
/* eslint-disable @typescript-eslint/no-explicit-any */
export function stationEvent(s: Station, e: any) {
  if (e.type === 'caps') {
    s.open = !!e.open;
    s.key = !e.node && e.open && e.bus >= 0 ? `${e.bus}-${e.port}` : '';
    s.node = e.node ?? '';
    s.detached = !e.open && !!e.detached;
    s.mac = e.mac ?? s.mac;
    if (e.open) { // (closed caps say nothing of the adapter: it keeps these, what it heard is still shown)
      s.bands = e.bands ?? (e.pid === 0xa81a ? ['5'] : ['2.4', '5']); // (a node of before caps had bands: the 8812EU)
      s.mt = mtCard(e.pid) ? e.pid : 0;
      s.cu = jaguar3(e.chip ?? '');
      s.usb3 = !!e.superspeed;
      s.shipUs = e.ship_us ?? 0;
      s.widest = Math.max(0, ...(e.rates ?? []).map((r: Rate) => (r.gapped ? 0 : r.fs)));
    }
    // where, and which adapter: its chip and the end of its MAC (two of a kind told apart)
    const who = e.open && e.chip ? `${e.chip}${s.mac ? ` …${s.mac.slice(-5)}` : ''}` : `#${e.slot}`;
    s.label = `${e.node_name ?? e.node ?? 'this PC'} · ${who}`;
    s.name = e.node ? String(e.node_name ?? e.node) : s.mac ? `…${s.mac.slice(-5)}` : `#${e.slot}`;
    s.detail = e.open ? [e.mac, !e.node && e.bus >= 0 ? `bus ${e.bus}` : '', `stream ${e.slot}`].filter(Boolean).join(' · ') : e.detached ? 'not on any node now' : 'no adapter open';
  } else if (e.type === 'settings') {
    s.light = e.dsp?.light;
    s.look = e.dsp?.look;
    if (!e.rx) return;
    s.gain = e.rx.agc ? 0 : e.rx.gain_db ?? 0;
    s.gainSet = e.rx.agc ? 'AGC' : `${e.rx.gain_db ?? 0} dB`;
    if (typeof e.rx.rate_sel === 'number') s.fs = rateOf(e.rx.rate_sel);
  } else if (e.type === 'status') {
    s.sweeping = !!e.rx?.sweep;
    s.centre = e.rx?.centre ?? 0;
    const banks = e.rx?.banks ?? 0, lost = (e.ring_dropped ?? 0) + (s.dropped ?? 0);
    const n = s.was ? banks - s.was.banks : 0;
    if (n > 0) s.skipped += 0.2 * ((100 * Math.max(0, lost - s.was!.lost)) / n - s.skipped);
    s.was = { banks, lost };
  } else if (e.type === 'elrs') {
    if (s.dropped === undefined) s.was = null; // (what it lost before is not new)
    s.dropped = e.dropped ?? 0;
  }
}
/* eslint-enable @typescript-eslint/no-explicit-any */

// An adapter that can be searched in the Fleet (for ELRS, the only look there): one that receives 2.4 GHz
export const canListen = (s: Station) => s.open && s.bands.includes('2.4');
// Those that listen, the widest first: the chosen ones (by MAC), or until some are chosen (null) one on each host, as
// a small board has room for one: not one that sweeps or is on 5 GHz while another could
export const earsOf = (all: Station[], chosen: string[] | null) => {
  const can = all.filter((s) => s.mac && canListen(s)).sort((a, b) => b.widest - a.widest || a.stream - b.stream);
  const best = [...can.filter((s) => !s.sweeping && s.centre < 3.7e9), ...can];
  return can.filter((s) => (chosen ? chosen.includes(s.mac) : best.find((x) => x.node === s.node) === s));
};

// The merged value of MHz k: the max over stations heard within the age window (NaN: none), and whose.
export function mergedFrom(list: Station[], k: number, now: number, win: number): [number, Station | null] {
  let v = NaN, from: Station | null = null;
  for (const s of list)
    if (now - s.at[k] < win && !(v >= s.val[k])) {
      v = s.val[k];
      from = s;
    }
  return [v, from];
}
export const merged = (list: Station[], k: number, now: number, win: number) => mergedFrom(list, k, now, win)[0];
// The weakest station's value of MHz k, for the scale (its line stays on it beside a stronger one). All-zero samples
// count only where no other station is heard; a row's lowest level is -150 dBFS a bin (protocol.h kDbMin).
const ZERO_DBFS = -149;
export function weakest(list: Station[], k: number, now: number, win: number) {
  let v = merged(list, k, now, win);
  for (const s of list)
    if (now - s.at[k] < win && s.val[k] < v && s.val[k] > ZERO_DBFS + 10 * Math.log10(1e6 / s.df) - s.gain) v = s.val[k]; // (as ingestRow's values)
  return v;
}
// The merged floating peak of MHz k: the max over stations heard within the window (NaN: none).
export function mergedPeak(list: Station[], k: number, now: number, win: number) {
  let v = NaN;
  for (const s of list) if (now - s.at[k] < win && !(v >= s.pk[k])) v = s.pk[k];
  return v;
}

// Auto scale (the Fleet view's and the overview's): from the floor (the quietest fifth of the values, less 8 dB)
// to over the highest trace, in 5 dB steps, at least 30 dB. A new peak widens it at once; otherwise it
// moves only when the fit has been 10 dB or more off for REFIT_MS (live rows refit it many times a
// second, which made the axis jump). sorted: the weakest station's value per cell, ascending.
export type Fit = { dbMin: number; dbMax: number; off: number }; // off: since when the fit is away (0: it is not)
const REFIT_MS = 3000;
export function fitScale(sorted: number[], top: number, prev: Fit | null, now: number): Fit {
  const enough = sorted.length > 10;
  const fMin = enough ? Math.floor((sorted[Math.floor(sorted.length * 0.2)] - 8) / 5) * 5 : -110;
  const fMax = enough ? Math.max(fMin + 30, Math.ceil((top + 5) / 5) * 5) : -30;
  if (!prev || !enough) return { dbMin: fMin, dbMax: fMax, off: 0 };
  if (fMax > prev.dbMax) return { dbMin: Math.min(prev.dbMin, fMin), dbMax: fMax, off: 0 }; // (a new peak: at once)
  if (Math.abs(fMin - prev.dbMin) < 10 && prev.dbMax - fMax < 10) return { ...prev, off: 0 };
  if (!prev.off) return { ...prev, off: now };
  return now - prev.off > REFIT_MS ? { dbMin: fMin, dbMax: fMax, off: 0 } : prev;
}
