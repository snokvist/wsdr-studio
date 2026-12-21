// SPDX-License-Identifier: GPL-2.0-only
// Who does what in the Fleet (BandView.tsx): an adapter's job is what its line says, or on Auto what the two
// switches of Look for leave for it. ELRS takes adapters that stay on 2.4 GHz, the analog scan shares its steps out
// between those it gets, and the rest show the spectrum (the hub's planner shares that out: planner.h).
import type { Band } from './channels';
import { mhz } from './util';

export type Job = 'elrs' | 'analog' | 'spectrum' | 'off'; // set by hand (none: Auto)
export type Want = { elrs: boolean; analog: boolean; low: boolean }; // Look for's switches; low: the low analog band too
// node: '' on this PC; widest: its widest span without gaps (Hz); top: the highest centre it tunes (util.tuneTop)
export type Adapter = { stream: number; mac: string; node: string; bands: Band[]; widest: number; top: number };
export type Does = { job: 'elrs' | 'analog' | 'watch'; centres: number[] } | { job: 'spectrum' | 'off' };

const WIDE = 40e6;
// ELRS's hop channel k (2400.4 + k MHz, 0.8 MHz wide) is inside a span
export const inSpan = (v: { centre: number; fs: number }, k: number) => v.centre - v.fs / 2 <= (2400 + k) * 1e6 && (2400.8 + k) * 1e6 <= v.centre + v.fs / 2;
export const canElrs = (a: Adapter) => a.bands.includes('2.4');
// (the finder sees a video signal within about 13 MHz of the centre of a 40 MHz span, docs/FPV.md)
export const canScan = (a: Adapter) => a.bands.includes('5') && a.widest >= WIDE;
export const SCAN_STEP = 25e6;
const SCAN_FROM = 5645e6, LOW_FROM = 5370e6, SCAN_TO = 5945e6; // channel E4 to E8; low: from L1
export const scanSteps = (low: boolean) => {
  const from = low ? LOW_FROM : SCAN_FROM;
  return Array.from({ length: Math.round((SCAN_TO - from) / SCAN_STEP) + 1 }, (_, i) => from + i * SCAN_STEP);
};

// watch: the adapter that shows a transmitter's picture stays on it, and with it (with) the others whose pictures are
// merged with its; the rest keep their jobs and share their scan steps
export type Watch = { stream: number; hz: number; with: number[] };
export function assign(all: Adapter[], set: Record<string, Job>, want: Want, watch?: Watch): Map<number, Does> {
  const out = new Map<number, Does>();
  const by = (j: Job) => all.filter((a) => set[a.mac] === j);
  const elrs = want.elrs ? by('elrs').filter(canElrs) : [], scan = want.analog ? by('analog').filter(canScan) : [];
  for (const a of all) out.set(a.stream, { job: set[a.mac] === 'off' ? 'off' : 'spectrum' });
  // On Auto, best for ELRS first: a wide span, then one the scan has less use for. Of a node's one searches (a small
  // board has no time for two).
  const free = all.filter((a) => (!set[a.mac] || (set[a.mac] === 'elrs' && !want.elrs) || (set[a.mac] === 'analog' && !want.analog)) && (canElrs(a) || canScan(a)))
    .sort((a, b) => Math.min(WIDE, b.widest) - Math.min(WIDE, a.widest) || +canScan(a) - +canScan(b) || a.top - b.top || a.stream - b.stream)
    .filter((a, i, l) => !a.node || (![...elrs, ...scan].some((x) => x.node === a.node) && l.findIndex((x) => x.node === a.node) === i));
  const most = want.analog ? 2 : 3; // (two have the whole band, a third the middle, where both are weak)
  const take = (a: Adapter) => void (elrs.push(a), free.splice(free.indexOf(a), 1));
  if (want.elrs) {
    for (const a of [...free]) {
      const last = want.analog && !scan.length && canScan(a) && !free.some((x) => x !== a && canScan(x)); // (the scan's only one)
      if (elrs.length < most && canElrs(a) && !last && (a.widest >= WIDE || !elrs.length)) take(a);
    }
    const a = free.find(canElrs);
    if (!elrs.length && a) take(a); // (one adapter for both: ELRS has it)
  }
  if (want.analog) scan.push(...free.filter(canScan));
  const on = new Set(watch ? [watch.stream, ...watch.with] : []);
  const rest = (l: Adapter[]) => l.filter((a) => !on.has(a.stream));
  rest(elrs).forEach((a, i, l) => out.set(a.stream, { job: 'elrs', centres: [l.length === 1 ? 2442e6 : [2422e6, 2462e6, 2442e6][i % 3]] }));
  // The scan: neighbouring steps to each, the low ones to those that do not reach the top
  let left = scanSteps(want.low);
  rest(scan).sort((a, b) => a.top - b.top || a.stream - b.stream).forEach((a, i, l) => {
    const mine = left.slice(0, Math.ceil(left.length / (l.length - i))).filter((c) => c <= a.top);
    left = left.slice(mine.length);
    if (mine.length) out.set(a.stream, { job: 'analog', centres: mine });
  });
  for (const a of all) if (on.has(a.stream)) out.set(a.stream, { job: 'watch', centres: [tuned(a, watch!.hz)] });
  return out;
}
const tuned = (a: Adapter, hz: number) => Math.min(a.top, Math.round(hz / 5e6) * 5e6);
// The picture is decoded on this PC, from 20 MHz without gaps (WATCH_FS: a fifth of a core less an adapter than at 40,
// the picture's noise about as low; docs/ANALOG-MERGE.md)
export const WATCH_FS = 20e6;
export const canWatch = (a: Adapter) => !a.node && canScan(a);
export const REACH = 5e6; // how far past the highest centre it tunes its picture may be
export const reaches = (a: Adapter, hz: number) => hz <= a.top + REACH;
// The adapter to watch a channel with: one that scans, else one on the spectrum, else one on ELRS
export function watcher(all: Adapter[], set: Record<string, Job>, want: Want, hz: number): Adapter | undefined {
  const does = assign(all, set, want), rank = (a: Adapter) => ['analog', 'spectrum', 'elrs'].indexOf(does.get(a.stream)!.job);
  return all.filter((a) => canWatch(a) && rank(a) >= 0 && reaches(a, hz)).sort((a, b) => rank(a) - rank(b) || a.stream - b.stream)[0];
}

// What a switch says: how many adapters it has, what they cover, why it has none, and whether it can be used
export type JobState = { n: number; text: string; why: string; usable: boolean };
const LACKS = { elrs: 'No adapter here receives 2.4 GHz.', analog: 'It needs an adapter that shows 40 MHz at 5 GHz without gaps, such as an 8812BU on USB 3.' };
// The adapters whose pictures are merged with the watcher's: the others that scan for analog video (the job switches
// choose them) and can show this one
export function mates(all: Adapter[], set: Record<string, Job>, want: Want, hz: number, eye: Adapter): Adapter[] {
  const does = assign(all, set, want);
  return all.filter((a) => a !== eye && does.get(a.stream)!.job === 'analog' && canWatch(a) && reaches(a, hz));
}
const gets = (all: Adapter[], set: Record<string, Job>, want: Want, k: 'elrs' | 'analog') => [...assign(all, set, want).values()].some((d) => d.job === k);
const only = (k: 'elrs' | 'analog'): Want => ({ elrs: k === 'elrs', analog: k === 'analog', low: false });
// There are adapters for either switch, not for both at once
export const eitherOr = (all: Adapter[], set: Record<string, Job>) =>
  (['elrs', 'analog'] as const).every((k) => gets(all, set, only(k), k)) && !(['elrs', 'analog'] as const).every((k) => gets(all, set, { elrs: true, analog: true, low: false }, k));
export function jobState(all: Adapter[], set: Record<string, Job>, want: Want, does: Map<number, Does>, job: 'elrs' | 'analog', periodMs: number): JobState {
  const on = all.flatMap((a) => {
    const d = does.get(a.stream);
    return d?.job === job ? [{ fs: Math.min(WIDE, a.widest), centres: d.centres }] : [];
  });
  const n = on.length, who = `${n} adapter${n === 1 ? '' : 's'}`;
  if (!n) {
    const usable = !all.length || gets(all, set, only(job), job);
    const why = !usable ? (all.some(job === 'elrs' ? canElrs : canScan) ? 'Every adapter that could do it has another job set below the plots.' : LACKS[job])
      : !want[job] ? '' : !all.length ? 'No adapter yet.' : 'No adapter is free for it: see their jobs below the plots.';
    return { n, text: job === 'elrs' ? 'Radio control links, 2.4 GHz' : 'Video transmitters, 5.6–5.9 GHz', why, usable };
  }
  if (job === 'elrs') {
    const has = (k: number) => on.some((a) => inSpan({ centre: a.centres[0], fs: a.fs }, k));
    return { n, text: `${who} · ${Array.from({ length: 80 }, (_, k) => k).filter(has).length} of the 80 channels`, why: '', usable: true };
  }
  const c = on.flatMap((a) => a.centres);
  const every = (Math.max(...on.map((a) => a.centres.length)) * periodMs) / 1e3;
  return { n, text: `${who} · ${mhz(Math.min(...c), 0)}–${mhz(Math.max(...c), 0)} MHz every ${every.toFixed(1)} s`, why: '', usable: true };
}
