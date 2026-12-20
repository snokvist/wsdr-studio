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
export type Does = { job: 'elrs' | 'analog'; centres: number[] } | { job: 'spectrum' | 'off' };

const WIDE = 40e6;
export const canElrs = (a: Adapter) => a.bands.includes('2.4');
// (the finder sees a video signal within about 13 MHz of the centre of a 40 MHz span, docs/FPV.md)
export const canScan = (a: Adapter) => a.bands.includes('5') && a.widest >= WIDE;
export const SCAN_STEP = 25e6;
const SCAN_FROM = 5645e6, LOW_FROM = 5370e6, SCAN_TO = 5945e6; // channel E4 to E8; low: from L1
export const scanSteps = (low: boolean) => {
  const from = low ? LOW_FROM : SCAN_FROM;
  return Array.from({ length: Math.round((SCAN_TO - from) / SCAN_STEP) + 1 }, (_, i) => from + i * SCAN_STEP);
};

export function assign(all: Adapter[], set: Record<string, Job>, want: Want): Map<number, Does> {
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
  elrs.forEach((a, i) => out.set(a.stream, { job: 'elrs', centres: [elrs.length === 1 ? 2442e6 : [2422e6, 2462e6, 2442e6][i % 3]] }));
  // The scan: neighbouring steps to each, the low ones to those that do not reach the top
  let left = scanSteps(want.low);
  scan.sort((a, b) => a.top - b.top || a.stream - b.stream).forEach((a, i) => {
    const mine = left.slice(0, Math.ceil(left.length / (scan.length - i))).filter((c) => c <= a.top);
    left = left.slice(mine.length);
    if (mine.length) out.set(a.stream, { job: 'analog', centres: mine });
  });
  return out;
}

// What a switch says: how many adapters it has and what they cover; why: it is on and has none
export type JobState = { n: number; text: string; why: string };
export function jobState(all: Adapter[], does: Map<number, Does>, job: 'elrs' | 'analog', periodMs: number): JobState {
  const on = all.flatMap((a) => {
    const d = does.get(a.stream);
    return d?.job === job ? [{ fs: Math.min(WIDE, a.widest), centres: d.centres }] : [];
  });
  const n = on.length, who = `${n} adapter${n === 1 ? '' : 's'}`;
  if (!n) return { n, text: job === 'elrs' ? 'Radio control links, 2.4 GHz' : 'Video transmitters, 5.6–5.9 GHz', why: !all.length ? 'No adapter yet.' : 'No adapter is free for it: see their jobs below the plots.' };
  if (job === 'elrs') {
    const has = (k: number) => on.some((a) => a.centres[0] - a.fs / 2 <= (2400 + k) * 1e6 && (2400.8 + k) * 1e6 <= a.centres[0] + a.fs / 2);
    return { n, text: `${who} · ${Array.from({ length: 80 }, (_, k) => k).filter(has).length} of the 80 channels`, why: '' };
  }
  const c = on.flatMap((a) => a.centres);
  const every = (Math.max(...on.map((a) => a.centres.length)) * periodMs) / 1e3;
  return { n, text: `${who} · ${mhz(Math.min(...c), 0)}–${mhz(Math.max(...c), 0)} MHz every ${every.toFixed(1)} s`, why: '' };
}
