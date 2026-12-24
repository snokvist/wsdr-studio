// SPDX-License-Identifier: GPL-2.0-only
// Formatting, the tuning grid, adapter capabilities and the viewer's preferences.
import type { Range } from './bands';
import { bandOfChan, type Band, type Channel } from './channels';
import type { Job, Want } from './fleetjobs';
import type { Device, Look, Rate } from './protocol';

export const FFTS = [1024, 2048, 4096, 8192, 16384];
export const rateOf = (rate_sel: number) => 80e6 / 2 ** rate_sel; // (-1: 160 MS/s, the MT7922)
export const RATES: Rate[] = [5, 4, 3, 2, 1, 0, -1].map((r) => ({ rate_sel: r, fs: rateOf(r) }));
// What an adapter carries continuously before Start (MS/s). An 8812BU plugged in at USB 2 counts as
// USB 3: Start switches it (and should that fail, the backend opens the widest continuous span).
export const contMsps = (d: Device) => (d.pid === 0xb812 && d.speed_mbps < 5000 ? 40 : d.max_msps);
// What an adapter offers before Start (after Start the backend's caps say it).
export const ratesFor = (d: Device | undefined, offsetTuning: boolean): Rate[] =>
  d
    ? RATES.filter((r) => (r.fs <= contMsps(d) * 1e6 || r.fs <= (d.gapped_msps ?? 0) * 1e6) && r.fs >= (d.min_msps ?? 0) * 1e6).map((r) => {
        const gapped = r.fs > contMsps(d) * 1e6;
        // as the backend: with offset tuning the 8812CU's 10/20 MHz gapped views come from a 40 MHz capture
        return { ...r, gapped, hw_fs: gapped && offsetTuning && jaguar3(d.chip) && r.fs <= 20e6 ? 40e6 : r.fs };
      })
    : RATES.filter((r) => r.rate_sel >= 0);
// Share of the time a gapped span samples: one 8192-sample bank, then shipping it: ~1.48 ms over USB 2,
// ~205 us over USB 3 (measured at 80 MS/s: 33 %), or what the adapter measured when it opened (shipUs, caps).
// The MT7922 at 160 MS/s sends pieces of ten banks, not one: 57 %, measured.
export const gappedDuty = (fs: number, usb3 = false, shipUs = 0) =>
  fs > 80e6 ? 0.57 : 8192 / fs / (8192 / fs + (shipUs > 0 ? shipUs * 1e-6 : usb3 ? 0.205e-3 : 1.48e-3));
// half the width of an 8822C's centre notch in a row of span fs (its RX DC rejection, ~-6 dB at +-1.5 % of
// fs): gapped runs only (an offset-tuned span keeps it out of view); 0 where there is none
export const chipNotchHalf = (cu: boolean, r: { gapped?: boolean; offset?: boolean }, fs: number) => (cu && r.gapped && !r.offset ? fs * 0.015 : 0);
// the share of time a gapped span samples, in whole %
export const gappedPct = (fs: number, usb3 = false, shipUs = 0) => Math.round(gappedDuty(fs, usb3, shipUs) * 100);
// the dB axis' label step for a span of `span` dB over `px` CSS px: 5 or 10 dB, coarser on a short plot so
// labels stay 16 px apart (11 px text), never wider than the span (its two ends stay labelled)
export const dbStep = (span: number, px: number) => {
  const st = [5, 10, 20, 50].find((s) => s >= (span > 60 ? 10 : 5) && (s * px) / Math.max(1, span) >= 16) ?? 50;
  return Math.max(5, Math.min(st, Math.floor(span / 5) * 5));
};
export const mhz = (hz: number, d = 1) => (hz / 1e6).toFixed(d);
// a span the backend searches for this look (engine.cpp, dsp_loop: the same rule)
export const searched = (look: Look, fs: number, gapped: boolean) => !gapped && (look === 'elrs' || fs === 20e6 || fs === 40e6);
export const spanLabel = (fs: number) => `${fs / 1e6} MHz`;
export const devKey = (d: Device) => `${d.bus}-${d.port}`;
// (the MT7922 and MT7921 are PCIe cards, listed with port "pci": no USB link or bus)
export const devLabel = (d: Device) =>
  d.port === 'pci' ? `${d.model} · PCIe` : `${d.model} · ${d.speed_mbps >= 5000 ? 'USB 3' : 'USB 2'} · bus ${d.bus}`;
export const devTitle = (d: Device) =>
  d.port === 'pci'
    ? `${d.model} (${d.chip}), PCIe card in SDR mode (mt-wifi-sdr)`
    : `${d.model} (${d.chip}), bus ${d.bus} port ${d.port}, ${d.speed_mbps} Mbit/s${d.controller ? `, host controller ${d.controller}` : ''}`;
export const bytes = (n: number) => (n >= 1e9 ? `${(n / 1e9).toFixed(n >= 1e11 ? 0 : 2)} GB` : `${(n / 1e6).toFixed(0)} MB`);
export const baseName = (p: string) => p.slice(p.lastIndexOf('/') + 1);
export const chanShort = (c: Channel) => `${c.band === '6' ? '6 GHz ' : ''}ch ${c.width === 40 ? c.ch + 2 : c.label}`;
export const fmtDur = (s: number) => (s >= 3600 ? `${(s / 3600).toFixed(1)} h` : s >= 60 ? `${Math.floor(s / 60)} min` : `${Math.max(0, Math.floor(s))} s`);
export const fmtClock = (s: number) => `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
// The radio tunes 2.4 GHz channels 1-13 (2412-2472, 5 MHz apart) and 14 (2484), and 5 GHz in 5 MHz
// steps from 5080 to 6165 MHz. The nearest tunable centre:
// (At a 40 MHz span a 5 GHz centre stays within 5090-6155 MHz; the request stays and is marked.)
// top: the adapter's highest centre (tuneTop)
export const snap = (f: number, top = 6165e6) => {
  if (f < 3.7e9) {
    if (f > 2478e6) return 2484e6;
    return 2412e6 + Math.min(12, Math.max(0, Math.round((f - 2412e6) / 5e6))) * 5e6;
  }
  return Math.min(top, Math.max(5080e6, Math.round(f / 5e6) * 5e6));
};
// The MediaTek cards (MT7922, MT7921): other tuning limits, one antenna from 80 MHz up
export const mtCard = (pid: number | undefined) => pid === 0x0616 || pid === 0x7961;
// The highest centre an adapter tunes: the MT7922 goes on into 6 GHz, to 6440 MHz; the MT7921 stops at 5945
export const tuneTop = (pid: number | undefined) => (pid === 0x0616 ? 6440e6 : pid === 0x7961 ? 5945e6 : 6165e6);
// (5: all above 2.4 GHz, 6 GHz too: one front end as far as tuning goes)
export const bandOf = (f: number): '2.4' | '5' => (f < 3.7e9 ? '2.4' : '5');
export const bandOfChans = (c: number[]) => (c.length ? bandOfChan(c[0]) : null); // (picked channels are on one band)
// The 8822C and 8822E: the same receive path (gapped wide spans, a centre notch in them)
export const jaguar3 = (chip: string) => /8822[CE]/.test(chip);
// The bands an adapter's front end receives (the 8812EU has no 2.4 GHz one, the MT7922 has 6 GHz too); no adapter: 2.4 and 5
export const bandsOf = (d: Device | undefined): Band[] => d?.bands ?? ['2.4', '5'];
export const hears = (d: Device | undefined, f: number) => bandsOf(d).includes(bandOf(f));
// The udev rule: self-contained, so it works from the AppImage; the same lines as wifi-sdr's tools/70-wsdr.rules
// and the README (tests/udev.test.ts checks both). Its number sorts before 73-seat-late.rules, where uaccess
// is applied (a later rule never gets it).
export const UDEV_RULES = [
  '0bda:b812',
  '0bda:c812',
  '0bda:a81a',
  '2357:0138', // TP-Link Archer T3U Plus: an RTL8812BU under TP-Link's vendor id
  '2357:0115', // TP-Link Archer T4U v3 (also an RTL8812BU)
  '2357:012d', // TP-Link Archer T3U (also an RTL8812BU)
  '2357:0116', // TP-Link Archer T5U Plus (also an RTL8812BU; not yet tested)
]
  .map((id) => {
    const [vid, pid] = id.split(':');
    return `SUBSYSTEM=="usb", ATTRS{idVendor}=="${vid}", ATTRS{idProduct}=="${pid}", TAG+="uaccess", MODE="0660", GROUP="plugdev"`;
  })
  .join('\n');
export const UDEV_CMD = `printf '%s\\n' '${UDEV_RULES.split('\n').join("' '")}' | sudo tee /etc/udev/rules.d/70-wsdr.rules > /dev/null && sudo udevadm control --reload`;
export const LOCKED = 'End the recording to change tuning or gain';
export const VIEW_COLOUR = ['#4fc3f7', '#c792ea'];
export const ANT_COLOUR: [string, string] = ['#ffab70', '#8fd694']; // Ant 1, Ant 2
export const SLOT_NAME = ['A', 'B'];

// Per-viewer preferences (display only); storage may be unavailable.
const PREFS_KEY = 'wsdr-studio.prefs';
export type Scale = { dbMin: number; dbMax: number; wfFloor: number };
export type Tuning = { freq: number; rate_sel: number; gain_db: number; agc: boolean };
export type Locks = { freq: boolean; span: boolean; gain: boolean };
export type Mode = 'single' | 'panorama' | 'compare' | 'map' | 'band';
export type DualMode = Extract<Mode, 'panorama' | 'compare'>; // the two-view modes (UI: Extend, Compare)
export const isDual = (m: Mode): m is DualMode => m === 'panorama' || m === 'compare'; // both views shown
export type Prefs = {
  smooth: number; wfMode: 'max' | 'avg'; scale: Scale | null; retuned: boolean; fft: number;
  tuning: Tuning | null; tuningB: Tuning | null;  // the last tuning of view A / B
  mode: Mode; locks: Locks; ghost: boolean;       // two views: Extend ('panorama', adjacent) or Compare (same channel)
  twoLast: DualMode;                              // the two-view mode the "Two views" button opens
  offsetTuning: boolean;                          // off: show what the adapter sees (notch included)
  sidebar: boolean;                               // sidebar shown
  showAvg: boolean; showPeak: boolean;            // traces drawn
  mapRange: Range; mapDwell: number; mapGapped: boolean; // Spectral Map: what it sweeps, ms per step, gapped steps allowed
  fleetRange: Range; bandPeriod: number;          // Fleet: the range shown, ms per sweep step
  fleetSidebar: boolean;                          // the sidebar shown in Fleet
  fleetLook: Want;                                // Fleet's Look for: what the adapters on Auto are set up for (fleetjobs.ts)
  fleetJobs: Record<string, Job>;                 // ... and those given a job by hand, by MAC
  fleetOff: Record<string, string>;               // ... this PC's that it leaves alone: the MAC by bus-port (as one is listed before it opens)
  fleetPlan: { chans: number[] | null; who: Record<string, number[]> }; // Fleet's spectrum sweep: the shared channels (null: all of 5 GHz); by MAC, an adapter's own
  look: Look;                                     // what the samples are searched for (the top bar's Look for)
  videoComb: boolean;                             // analog video: the decoder's comb filter (the video panel's Comb)
  recFormat: RecFormat;                           // what ● Rec writes
};
// sigmf: the path shown as int16 I,Q, for other SDR tools; pk48: the adapter's words packed losslessly,
// both paths (wifi-sdr README "Recording format")
export type RecFormat = 'sigmf' | 'pk48';
// data bytes per sample, to estimate a recording's rate: SigMF int16 I + Q; pk48 typical, from wifi-sdr's
// measurements (README "Recording format": 8812BU 2.8x smaller than the 8-byte words, 8812CU 1.25x with AGC)
export const recBytesPerSample = (f: RecFormat, cu: boolean) => (f === 'pk48' ? (cu ? 6.4 : 2.8) : 4);
// Preferences live in a file of the app's (the shell's bridge) so they do not depend on the page's
// origin, which includes the backend's port; the browser's storage is the fallback (and the old place).
type PrefsBridge = { prefs?: { load(): string | null; save(s: string): void } };
const bridge = () => (window as unknown as { wsdr?: PrefsBridge }).wsdr?.prefs;
export function loadPrefs(): Prefs {
  const d: Prefs = {
    smooth: 0.7, wfMode: 'max', scale: null, retuned: false, fft: 8192, tuning: null, tuningB: null,
    mode: 'single', twoLast: 'panorama', locks: { freq: true, span: true, gain: false }, ghost: true, offsetTuning: false,
    sidebar: true, showAvg: true, showPeak: true, mapRange: 'u12', mapDwell: 250, mapGapped: false, fleetRange: '5', bandPeriod: 300, fleetSidebar: false, fleetLook: { elrs: false, analog: false, low: false }, fleetJobs: {}, fleetOff: {}, fleetPlan: { chans: null, who: {} }, look: 'off', videoComb: true,
    recFormat: 'sigmf',
  };
  try {
    const p = JSON.parse(bridge()?.load() ?? localStorage.getItem(PREFS_KEY) ?? '{}');
    // before v3: dual (on/off) and layout (row: side by side, column: stacked)
    if (p.mode === undefined && p.dual !== undefined) p.mode = p.dual ? (p.layout === 'column' ? 'compare' : 'panorama') : 'single';
    delete p.dual;
    delete p.layout;
    delete p.collapsed; // before: folding sidebar sections
    delete p.mapGapped; // a gapped span is picked in a session, never remembered (the views' spans too)
    if (p.recFormat !== 'pk48') delete p.recFormat;
    if (p.look === undefined && p.wifiMarks) p.look = 'all'; // before Look for: the "Mark signals" switch
    delete p.wifiMarks;
    p.fleetRange ??= p.bandRange ?? d.fleetRange; // (the old one stays as it was: an older version cannot read the FPV ranges)
    delete p.fleetLocal; // before: this PC's adapters were added to the Fleet one by one,
    delete p.fleetEars; // and the ones to search picked there
    if (p.fleetPlan?.who) p.fleetPlan.who = Object.fromEntries(Object.entries(p.fleetPlan.who).filter(([, w]) => Array.isArray(w)));
    return { ...d, ...p, fleetPlan: { ...d.fleetPlan, ...p.fleetPlan } }; // (a test build's prefs had no who)
  } catch {
    return d;
  }
}
export function savePrefs(p: Prefs) {
  try {
    const s = JSON.stringify(p);
    const b = bridge();
    if (b) b.save(s);
    else localStorage.setItem(PREFS_KEY, s);
  } catch {
    /* private window */
  }
}
