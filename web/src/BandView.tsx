// SPDX-License-Identifier: GPL-2.0-only
// Fleet: every adapter at once, this PC's (opened here on streams 2-15, never views A and B) and the hub's nodes'
// (16+) (docs/MULTISTATION.md step 6). Each has a job: ELRS, the analog scan or the spectrum, set on its line or, on
// Auto, by the switches of Look for (fleetjobs.ts). The hub's plan puts them all to work (planner.h): the ELRS and
// analog ones on the steps given here, the others on a share of the spectrum sweep's channels (PlanDrawer.tsx).
// Leaving the Fleet stops the plan and closes this PC's adapters.
// Built from every live row of every fleet stream (the model: fleetdata.ts).
// Above, the merged spectrum (the max over adapters heard within the age window) and, as layers, each
// adapter's own line. Below, one lane per adapter, the merged lane on top and, for two picked adapters
// on the same channels, the difference A − B.
import { Fragment, useCallback, useEffect, useLayoutEffect, useRef, useState, type MouseEvent } from 'react';
import { createPortal } from 'react-dom';
import { RANGES, chanRuns, chansOf, fitRange, freqAt, heardRange, pos, rangesFor, stretchesOfChans, sweepPlan, type Range } from './bands';
import { diffPx, fadePx, heatPx } from './colormap';
import { VIEWS, type Hub } from './hub';
import type { Device, Look } from './protocol';
import { assign, canElrs, canScan, canWatch, eitherOr, jobState, mates, REACH, reaches, watcher, WATCH_FS, type Job, type Want, type Watch } from './fleetjobs';
import type { AnalogStore } from './look/analog';
import type { Listen, LookView } from './look/index';
import { centre } from './channels';
import { bandOfChans, bandsOf, devKey, gappedPct, devLabel, mhz, type Prefs, type Scale } from './util';
import { COLOURS, PEAK_DB_S, clearStation, fitScale, ingestRow, levelsCompare, merged, mergedFrom, mergedPeak, newStation, stationEvent, weakest, type Fit, type Station } from './fleetdata';
import { BandDetail } from './BandDetail';
import { PERIODS, PlanDrawer, type PlanRow, type PlanShare } from './PlanDrawer';
import { Seg } from './ui';
import { TapPanel } from './taps/TapPanel';
import type { TapFrame, TapStatus } from './taps/index';

const AXIS_W = 46; // CSS px gutter on the left, as the other plots (the band ruler above lines up with it)
const TOP = 32; // (room under the caption for the plan's share bars)
const AXIS_H = 22;
const LANE_H = 16;
const GAPPED_TITLE = 'Takes its span in short slices: covers its share as fast, but samples only part of each step. Short bursts can be missed.';
const AGES: [number, string][] = [[10, '10 s'], [60, '1 min'], [300, '5 min']];

type PlanEvent = { on: boolean; revisit_s?: number; stretches?: [number, number][]; assignments?: PlanShare[]; adapters?: Record<string, 'out' | { stretches?: [number, number][]; fs?: number }> };
const JOBS: [Job | 'auto', string][] = [['auto', 'Auto'], ['elrs', 'ELRS'], ['analog', 'Analog'], ['spectrum', 'Spectrum'], ['off', 'Off']];
// An adapter that does not open (it may still be closing in a view), or stops again soon: tried a few times, then seldom
const TRIES = 3, AGAIN_MS = 4000, SELDOM_MS = 60000, SOON_MS = 30000;
const AWAY_MS = 3000; // a node's adapter that went away keeps its job this long (the hub's plan waits too)

export type FleetKeys = { esc: () => boolean }; // esc: whether it closed something

export function BandView(p: {
  hub: Hub; pairing: Pairing | null; range: Range; setRange: (r: Range) => void; wfMode: 'max' | 'avg'; smooth: number;
  period: number; setPeriod: (ms: number) => void; // the plan's step time
  plan: Prefs['fleetPlan']; setPlan: (x: Partial<Prefs['fleetPlan']>) => void; // the spectrum sweep's channels
  setKeys: (k: FleetKeys | null) => void; // what App's shortcuts call here
  scale: Scale | null; // the user's scale; null: Auto
  showAvg: boolean; showPeak: boolean; toggleTrace: (t: 'avg' | 'peak') => void; // the traces (shared with the other views)
  devices: Device[]; // this PC's adapters
  off: Prefs['fleetOff']; setOff: (key: string, mac?: string) => void; // which of them are left alone, by bus-port (mac: '' not known yet; left out: back on Auto)
  want: Want; jobs: Prefs['fleetJobs']; setJob: (mac: string, j: Job | 'auto') => void; // Look for's switches, the jobs set by hand
  setListen: (x: Listen | null) => void; analog: AnalogStore; // for the panel: what the adapters do, what the scan found
  watched: number | null; setWatched: (hz: number | null) => void; // the analog channel whose picture is shown (Hz)
  comb: boolean; setComb: (on: boolean) => void; // the video decoders' comb filter (the panel's Comb)
  sidebar: HTMLElement | null; // where the sidebar's groups go
}) {
  const [lo, hi] = RANGES[p.range].edge;
  const n = Math.ceil((hi - lo) / 1e6);
  const spRef = useRef<HTMLCanvasElement>(null);
  const lnRef = useRef<HTMLCanvasElement>(null);
  const st = useRef({ stations: new Map<number, Station>(), nodes: new Map<string, NodeSeen>(), raf: 0 });
  const [, setTick] = useState(0); // the table below redraws once a second
  const [age, setAge] = useState(60);
  const [layers, setLayers] = useState(true);
  const [diff, setDiff] = useState<[number | null, number | null]>([null, null]);
  const [hover, setHover] = useState<{ x: number; y: number; text: string; left: boolean } | null>(null);
  const [note, setNote] = useState<string | null>(null);
  const pairing = p.pairing; // the hub's pairing (lan.h; App keeps it: PairBar)
  const ask = (cmd: string, args: Record<string, unknown>) => p.hub.request(cmd, args);
  const [detail, setDetail] = useState<{ stream: number; freq: number } | null>(null); // the clicked frequency's adapter, at full resolution
  const [planEv, setPlanEv] = useState<PlanEvent>({ on: false });
  const told = useRef(''); // what the panel was last told,
  const asked = useRef(new Map<number, string>()); // ... and by stream what an adapter was asked to look for (and its light), until it says so
  const [drawer, setDrawer] = useState(false); // the plan's settings shown
  const [link, setLink] = useState(0); // goes up when the hub needs the plan again
  const [more, setMore] = useState(''); // the adapter whose other settings are open
  const [planRow, setPlanRow] = useState(''); // the drawer's picked row: '' the shared channels, else an adapter's MAC
  const opts = useRef({ age, layers, diff, wfMode: p.wfMode, smooth: p.smooth });
  const planRef = useRef<PlanEvent>({ on: false });
  const firstPass = useRef(0); // when the plan has been once over its channels (ms): before, some are not heard yet
  const drawRef = useRef<() => void>(() => {});
  const opening = useRef(new Map<number, string>()); // stream -> the adapter being opened there
  const tried = useRef(new Map<string, { n: number; at: number; why: string }>()); // this PC's that this view opened: failures, when, and why it is not open ('': it opened)
  const here = useRef(new Map<number, number>()); // when a stream was last open (ms)
  const scanning = useRef(new Set<number>()); // the streams that scan for analog video
  const mine = useRef(new Set<number>()); // the streams this view opened: leaving closes these (not another window's or a script's)
  const gone = useRef(false); // left: an open still in flight is closed when it lands
  const coverRef = useRef({ v: 0, t: 0 }); // the coverage readout's stalest age, held 3 s (it does not flicker)
  const fitRef = useRef<Fit | null>(null); // Auto's scale now (fitScale)
  useEffect(() => {
    opts.current = { age, layers, diff, wfMode: p.wfMode, smooth: p.smooth };
    requestDraw();
  });

  const station = (stream: number): Station => {
    const m = st.current.stations;
    let s = m.get(stream);
    if (!s) {
      s = newStation(stream, n);
      m.set(stream, s);
    }
    return s;
  };

  // a new range: nothing heard yet on it
  useLayoutEffect(() => {
    for (const s of st.current.stations.values()) clearStation(s, n);
    fitRef.current = null;
    requestDraw();
  }, [p.range]); // eslint-disable-line react-hooks/exhaustive-deps

  useEffect(
    () =>
      p.hub.subscribe({
        slot: null,
        any: (r) => {
          if (r.slot < VIEWS) return; // (views A and B are never the fleet's)
          if (scanning.current.has(r.slot)) {
            const s = station(r.slot); // (levels compare between cards of a kind, and on AGC with no other's)
            p.analog.row(r, s.gain, s.gainSet === 'AGC' ? `AGC ${r.slot}` : `${s.mt}`);
          }
          if (ingestRow(station(r.slot), r, (f) => (f >= lo && f < lo + n * 1e6 ? Math.floor((f - lo) / 1e6) : -1), opts.current.smooth)) requestDraw();
        },
        event: (e) => {
          const t = st.current;
          if (e.type === 'plan') {
            if (!e.on && planRef.current.on) setLink((x) => x + 1); // (another window left the Fleet: this one's goes on)
            setPlanEv(e);
            firstPass.current = Date.now() + ((e.revisit_s ?? 0) + 2) * 1e3;
            planRef.current = e;
            requestDraw();
            return;
          }
          if (e.type === 'node' && typeof e.node === 'string') {
            const was = t.nodes.get(e.node), up = e.state === 'up';
            t.nodes.set(e.node, {
              up,
              since: up && was?.up ? was.since : Date.now(),
              devices: Array.isArray(e.devices) ? e.devices.length : (was?.devices ?? -1),
            });
            return;
          }
          if (typeof e.slot !== 'number' || e.slot < VIEWS) return;
          if (e.type === 'wifi' && scanning.current.has(e.slot)) p.analog.add(e.slot, e.other ?? [], Date.now());
          stationEvent(station(e.slot), e);
        },
      }),
    [p.hub, n, lo], // eslint-disable-line react-hooks/exhaustive-deps
  );
  // Each time the socket comes up (a reconnected client is a new one at the server)
  const watching = useRef(false);
  useEffect(() => void (watching.current = p.watched !== null));
  useEffect(() => {
    let since = 0;
    return p.hub.subscribe({
      slot: null,
      // a picture still decoded for a page that went away (reloaded, or its socket dropped as it stopped it)
      event: (e) => {
        if (e.type === 'tap' && e.on && e.slot >= VIEWS && !watching.current && Date.now() - since < 2000)
          p.hub.request('tap', { stream: e.slot, kind: e.kind, freq: 0, watch: e.watch }).catch(() => {});
      },
      connection: (up) => {
        if (!up) return;
        since = Date.now();
        setLink((x) => x + 1);
        p.hub.request('fleet', { watch: true }).catch(() => {});
      },
    });
  }, [p.hub]);
  // Leaving closes the fleet down: the plan stops (the hub's one plan: another window in the Fleet then
  // sends its own again), the streams this view opened close, and the hub's nodes stop sending rows if no other window
  // shows the fleet.
  useEffect(() => {
    gone.current = false;
    return () => {
      gone.current = true;
      void p.hub.request('fleet', { watch: false }).catch(() => {});
      if (planRef.current.on) void p.hub.request('plan', { stop: true }).catch(() => {});
      for (const s of st.current.stations.values()) // (also one that has not answered yet)
        if (s.open && (asked.current.has(s.stream) || (s.look && s.look !== 'off') || (!s.node && s.light)))
          void p.hub.request('dsp', { stream: s.stream, look: 'off', ...(s.node ? {} : { light: false }) }).catch(() => {});
      asked.current.clear();
      p.setListen(null);
      p.setWatched(null);
      told.current = '';
      for (const stream of mine.current) void p.hub.request('close', { stream }).catch(() => {});
      mine.current.clear();
    };
  }, [p.hub]);
  useEffect(() => {
    const id = setInterval(() => {
      setTick((x) => x + 1);
      requestDraw(); // (ages move on)
    }, 1000);
    return () => clearInterval(id);
  }, []);

  function requestDraw() {
    const s = st.current;
    if (s.raf) return;
    s.raf = requestAnimationFrame(() => {
      s.raf = 0;
      drawRef.current(); // (this render's draw: the 1 s timer's closure is the first render's)
    });
  }

  // Which stations are drawn: open ones, and any that has heard something, not those switched off.
  // A forgotten node's rows go (an offline one's stay: back, it takes them again).
  const paired = pairing ? new Set(pairing.nodes.map((n) => n.id)) : null;
  const shown = () =>
    [...st.current.stations.values()]
      .filter((s) => p.jobs[s.mac] !== 'off' && (s.open || (s.at.some((x) => x > 0) && (!s.node || !paired || paired.has(s.node)))))
      .sort((a, b) => a.stream - b.stream);
  // each station's colour by its place in the list: worked out once per draw (draw() calls this per pixel
  // column; shown() walks every station's MHz)
  const colours = useRef(new Map<number, string>());
  const colourOf = (s: Station) => colours.current.get(s.stream) ?? COLOURS[shown().indexOf(s) % COLOURS.length];

  // The two adapters compared: the two picked (an adapter's More)
  const pairOf = (d: [number | null, number | null]): [Station, Station] | null => {
    const a = st.current.stations.get(d[0] ?? -1), b = st.current.stations.get(d[1] ?? -1);
    return a && b && a !== b ? [a, b] : null;
  };

  drawRef.current = draw;
  function draw() {
    const sp = spRef.current, ln = lnRef.current;
    if (!sp || !ln) return;
    const { age: ageS, layers: lay, diff: dif } = opts.current, win = ageS * 1000, now = Date.now();
    const list = shown();
    colours.current = new Map(list.map((s, i) => [s.stream, COLOURS[i % COLOURS.length]]));
    const pair = pairOf(dif);
    const lanes = 1 + list.length + (pair ? 1 : 0);
    ln.style.height = `${lanes * LANE_H}px`;
    const d = window.devicePixelRatio || 1;
    for (const c of [sp, ln]) {
      const w = Math.max(1, Math.round(c.clientWidth * d)), h = Math.max(1, Math.round(c.clientHeight * d));
      if (c.width !== w || c.height !== h) [c.width, c.height] = [w, h];
    }
    const L = Math.round(AXIS_W * d), w = Math.floor(sp.width - L);
    if (w <= 0) return;
    const { groups, whole } = RANGES[p.range];
    const col = new Int32Array(w); // the MHz under each pixel column (-1: between channel groups)
    for (let x = 0; x < w; x++) {
      const f = freqAt(p.range, (x + 0.5) / w);
      const inGroup = whole || groups.some((g) => f >= centre(g.chans[0]) - g.half && f <= centre(g.chans[g.chans.length - 1]) + g.half);
      const k = Math.floor((f - lo) / 1e6);
      col[x] = inGroup && k >= 0 && k < n ? k : -1;
    }
    // the scale: from the weakest adapter's floor to over the merged peak
    const all: number[] = [];
    let top = -Infinity; // (the highest trace drawn: the peak's when shown)
    for (let k = 0; k < n; k++) {
      const v = merged(list, k, now, win);
      if (Number.isFinite(v)) all.push(weakest(list, k, now, win)), (top = Math.max(top, v));
      const pk = p.showPeak ? mergedPeak(list, k, now, win) : NaN;
      if (Number.isFinite(pk)) top = Math.max(top, pk);
    }
    all.sort((a, b) => a - b);
    let dbMin: number, dbMax: number;
    if (p.scale) {
      ({ dbMin, dbMax } = p.scale);
    } else {
      fitRef.current = fitScale(all, top, fitRef.current, now);
      ({ dbMin, dbMax } = fitRef.current);
    }

    // spectrum: each station's line (layers), the merged line over them
    const c = sp.getContext('2d')!, H = sp.height, T = TOP * d, ph = H - AXIS_H * d;
    c.fillStyle = '#0b0e13';
    c.fillRect(0, 0, sp.width, H);
    c.fillStyle = '#141a22';
    for (let x = 0; x < w; x++) if (col[x] < 0) c.fillRect(L + x, T, 1, ph - T);
    const yOf = (db: number) => T + (ph - T) * (1 - (db - dbMin) / (dbMax - dbMin));
    c.font = `${11 * d}px system-ui, sans-serif`;
    c.fillStyle = '#8d99a8';
    c.textAlign = 'right';
    for (let db = Math.ceil(dbMin / 10) * 10; db <= dbMax; db += 10) {
      c.fillText(`${db}`, L - 4 * d, yOf(db) + 4 * d);
      c.fillStyle = '#1b222c';
      c.fillRect(L, Math.round(yOf(db)), w, 1);
      c.fillStyle = '#8d99a8';
    }
    const line = (val: (k: number) => number, colour: string, width: number) => {
      c.strokeStyle = colour;
      c.lineWidth = width * d;
      c.beginPath();
      let pen = false;
      for (let x = 0; x < w; x++) {
        const v = col[x] < 0 ? NaN : val(col[x]);
        if (!Number.isFinite(v)) { pen = false; continue; }
        const y = yOf(Math.max(dbMin, Math.min(dbMax, v)));
        if (pen) c.lineTo(L + x + 0.5, y); else c.moveTo(L + x + 0.5, y);
        pen = true;
      }
      c.stroke();
    };
    // each adapter's own line, faint; over them the merged one, in the colour of the adapter that gave
    // each MHz (so whose part is whose, and where two overlap which heard more, reads off the plot)
    if (p.showPeak) line((k) => mergedPeak(list, k, now, win), '#8d99a8', 1);
    if (lay && p.showAvg) {
      c.globalAlpha = 0.45;
      for (const s of list) line((k) => (now - s.at[k] < win ? s.val[k] : NaN), colourOf(s), 1);
      c.globalAlpha = 1;
    }
    c.lineWidth = 2 * d;
    let prev: [number, number, string] | null = null; // the last point drawn and its colour
    for (let x = 0; x < w && p.showAvg; x++) {
      const [v, from] = col[x] < 0 ? [NaN, null] : mergedFrom(list, col[x], now, win);
      if (!Number.isFinite(v) || !from) {
        prev = null;
        continue;
      }
      const y = yOf(Math.max(dbMin, Math.min(dbMax, v))), colour = colourOf(from);
      if (prev) {
        c.strokeStyle = colour;
        c.beginPath();
        c.moveTo(prev[0], prev[1]);
        c.lineTo(L + x + 0.5, y);
        c.stroke();
      }
      prev = [L + x + 0.5, y, colour];
    }
    // the plan's shares: a bar in each adapter's colour over the part it sweeps
    // (the shared ones on one line, those on their own channels each on one above it: they may overlap)
    const pe = planRef.current;
    let ownN = 0;
    if (pe.on)
      for (const a of pe.assignments ?? []) {
        const s = st.current.stations.get(a.stream);
        if (!s || a.hi < lo || a.lo > hi) continue; // (one on the other band: not here)
        const own = pe.adapters?.[s.mac], x0 = L + w * pos(p.range, a.lo), x1 = L + w * pos(p.range, a.hi), up = own && own !== 'out' && own.stretches ? 1 + Math.min(2, ownN++) : 0;
        c.fillStyle = colourOf(s);
        c.fillRect(Math.round(x0), Math.round(T - (4 + 3 * up) * d), Math.max(1, Math.round(x1 - x0)), Math.round(2 * d));
      }
    // coverage: over the plan's stretches (a plan running) or the MHz any adapter has heard here, how long
    // ago the stalest was heard (the revisit time as it is) and how many were not heard within the window
    let stalest = 0, missed = 0, cells = 0;
    // (what is swept: the shared stretches if some adapter shares them, and each own adapter's; merged)
    const swept: [number, number][] = [];
    let counted = false;
    for (const a of pe.on ? pe.assignments ?? [] : []) {
      const w = a.own ? pe.adapters?.[st.current.stations.get(a.stream)?.mac ?? ''] : undefined;
      if (a.own && (!w || w === 'out' || !w.stretches)) swept.push([a.lo, a.hi]); // (given steps)
      else if (w && w !== 'out') swept.push(...w.stretches!);
      else if (!a.own && !counted) counted = !!swept.push(...(pe.stretches ?? []));
    }
    swept.sort((x, y) => x[0] - y[0]);
    const planned: [number, number][] = [];
    for (const [a, b] of swept)
      if (planned.length && a <= planned[planned.length - 1][1]) planned[planned.length - 1][1] = Math.max(planned[planned.length - 1][1], b);
      else planned.push([a, b]);
    let j = 0;
    for (let k = 0; k < n; k++) {
      const f = lo + (k + 0.5) * 1e6;
      let newest = 0;
      for (const s of list) newest = Math.max(newest, s.at[k]);
      while (j < planned.length && planned[j][1] <= f) j++;
      if (pe.on && planned.length ? !(j < planned.length && f >= planned[j][0]) : newest === 0) continue;
      cells++;
      if (!newest || now - newest > win) missed++;
      else stalest = Math.max(stalest, now - newest);
    }
    const held = coverRef.current;
    if (stalest >= held.v || now - held.t > 3000) coverRef.current = { v: stalest, t: now };
    const revisit = Math.ceil(coverRef.current.v / 500) / 2; // (s, up to the half second)
    const ageText = AGES.find((a) => a[0] === ageS)?.[1];
    const here = list.filter((s) => s.at.some((t) => now - t < win)).length; // (on this range)
    if (!pe.on || now < firstPass.current) missed = 0; // (its first pass is not over)
    const cover = !cells || (pe.on && now < firstPass.current) ? '' : missed
      ? ` · ${missed} of ${cells} MHz of the plan not heard within ${ageText}`
      : ` · every MHz of the plan heard ${coverRef.current.v < 300 ? 'continuously' : `at least every ${revisit} s`}`;
    c.textAlign = 'left';
    c.fillStyle = missed ? '#e0a95a' : '#8d99a8';
    c.fillText(list.length ? `dB per MHz, gain removed · ${here} adapter${here === 1 ? '' : 's'} here${cover}` : 'no adapter yet', L + 6 * d, 14 * d);

    // lanes: merged, each station (faded by age), the difference
    const g = ln.getContext('2d')!, lh = Math.round(LANE_H * d);
    g.fillStyle = '#0b0e13';
    g.fillRect(0, 0, ln.width, ln.height);
    const img = g.createImageData(w, lh);
    const px = new Uint32Array(img.data.buffer);
    const lane = (row: number, valAt: (k: number) => [number, number] | null, label: string, swatch: string | null) => {
      for (let x = 0; x < w; x++) {
        const k = col[x], va = k < 0 ? null : valAt(k);
        let colour = k < 0 ? 0xff221a14 : 0xff1c1712; // between groups / not heard
        if (va && Number.isFinite(va[0])) colour = fadePx(heatPx(va[0], dbMin, dbMax), va[1], win);
        for (let y = 0; y < lh - Math.round(d); y++) px[y * w + x] = colour;
      }
      g.putImageData(img, L, row * lh);
      g.fillStyle = '#8d99a8';
      g.font = `${10 * d}px system-ui, sans-serif`;
      g.textAlign = 'right';
      if (swatch) {
        g.fillStyle = swatch;
        g.fillRect(L - 12 * d, row * lh + 4 * d, 8 * d, lh - 8 * d);
      } else g.fillText(label, L - 4 * d, row * lh + lh - 4 * d);
    };
    // the lanes' colour (the top bar's max | mean, labelled Lanes here): the floating peak (strong signals stand out, however
    // seldom they send) or the average (how busy a channel is)
    const pkLanes = opts.current.wfMode === 'max';
    lane(0, (k) => {
      const v = pkLanes ? mergedPeak(list, k, now, win) : merged(list, k, now, win);
      let a = Infinity;
      for (const s of list) if (now - s.at[k] < win) a = Math.min(a, now - s.at[k]);
      return Number.isFinite(v) ? [v, a] : null;
    }, 'all', null);
    list.forEach((s, i) => lane(1 + i, (k) => (s.at[k] > 0 && now - s.at[k] < win ? [pkLanes ? s.pk[k] : s.val[k], now - s.at[k]] : null), '', colourOf(s)));
    if (pair) {
      const [a, b] = pair, row = 1 + list.length;
      for (let x = 0; x < w; x++) {
        const k = col[x];
        let colour = k < 0 ? 0xff221a14 : 0xff1c1712;
        if (a && b && k >= 0 && now - a.at[k] < win && now - b.at[k] < win) colour = diffPx(a.val[k] - b.val[k]);
        for (let y = 0; y < lh - Math.round(d); y++) px[y * w + x] = colour;
      }
      g.putImageData(img, L, row * lh);
      g.fillStyle = '#8d99a8';
      g.textAlign = 'right';
      g.fillText('A−B', L - 4 * d, row * lh + lh - 4 * d);
      g.fillStyle = colourOf(a);
      g.fillRect(L - 44 * d, row * lh + 4 * d, 6 * d, lh - 8 * d);
      g.fillStyle = colourOf(b);
      g.fillRect(L - 36 * d, row * lh + 4 * d, 6 * d, lh - 8 * d);
    }
  }

  // hover: the MHz and what each adapter has there
  const onMove = (e: MouseEvent<HTMLCanvasElement>, lanes: boolean) => {
    const r = e.currentTarget.getBoundingClientRect();
    const x = e.clientX - r.left - AXIS_W, w = r.width - AXIS_W;
    if (x < 0 || x > w) return setHover(null);
    const f = freqAt(p.range, x / w), k = Math.floor((f - lo) / 1e6), now = Date.now(), win = age * 1000;
    if (k < 0 || k >= n) return setHover(null);
    const list = shown();
    const parts = list.map((s) => {
      const heard = s.at[k] > 0, a = (now - s.at[k]) / 1000;
      return `${s.label}: ${heard ? `${s.val[k].toFixed(0)} dB/MHz (peak ${s.pk[k].toFixed(0)}), ${a < 1 ? 'now' : `${a.toFixed(0)} s ago`}${a * 1000 > win ? ' (stale)' : ''}` : 'not heard'}`;
    });
    if (lanes) {
      const row = Math.floor((e.clientY - r.top) / LANE_H);
      if (row >= 1 && row <= list.length) parts.splice(0, parts.length, parts[row - 1]);
    }
    const box = e.currentTarget.parentElement!.getBoundingClientRect(), bx = e.clientX - box.left;
    setHover({ x: bx, y: e.clientY - box.top, text: `${mhz(lo + k * 1e6, 0)} MHz\n${parts.join('\n') || 'no adapter'}`, left: bx > box.width - 420 });
  };

  // A click: that frequency's live rows at full resolution (BandDetail), from the adapter heard there
  // most recently, or the lane's adapter on its lane
  const onClick = (e: MouseEvent<HTMLCanvasElement>, lanes: boolean) => {
    const r = e.currentTarget.getBoundingClientRect();
    const x = e.clientX - r.left - AXIS_W, w = r.width - AXIS_W;
    if (x < 0 || x > w) return;
    const f = freqAt(p.range, x / w), k = Math.floor((f - lo) / 1e6);
    if (k < 0 || k >= n) return;
    const list = shown(), row = lanes ? Math.floor((e.clientY - r.top) / LANE_H) : 0;
    const s = row >= 1 && row <= list.length ? list[row - 1] : list.filter((x) => x.at[k] > 0).sort((a, b) => b.at[k] - a.at[k])[0];
    if (s) setDetail({ stream: s.stream, freq: Math.round(f / 1e5) * 1e5 });
  };

  // This PC's adapter into the fleet: opened on the stream it last had, else the lowest free one 2-15, at its widest
  // continuous span (the running plan takes it in at once: the hub plans again)
  async function add(d: Device) {
    const k = devKey(d), stations = [...st.current.stations.values()];
    let stream = stations.find((x) => x.key === k)?.stream ?? VIEWS;
    if (stream === VIEWS) {
      const used = new Set(stations.filter((x) => x.open).map((x) => x.stream));
      while (stream < 16 && (used.has(stream) || opening.current.has(stream))) stream++;
    }
    const fail = (why: string) => void tried.current.set(k, { n: (tried.current.get(k)?.n ?? 0) + 1, at: Date.now(), why });
    if (stream >= 16) return fail('the Fleet holds at most 14 of this PC’s adapters');
    const plan = sweepPlan(heardRange(p.range, d), d, false);
    if (!plan) return fail('it has no span to open with');
    opening.current.set(stream, k);
    try {
      await p.hub.request('open', { stream, pid: d.pid, bus: d.bus, port: d.port, freq: plan.centres[0], rate_sel: plan.rate_sel, wide: true });
      if (gone.current) return void p.hub.request('close', { stream }).catch(() => {}); // (left meanwhile)
      mine.current.add(stream);
      tried.current.set(st.current.stations.get(stream)?.key || k, { n: tried.current.get(k)?.n ?? 0, at: Date.now(), why: '' });
    } catch (e) {
      fail((e as Error).message);
    } finally {
      opening.current.delete(stream);
      setTick((x) => x + 1); // (the next one's turn)
    }
  }
  async function tell(x: Station, cmd: 'dsp' | 'set', args: Record<string, unknown>) {
    setNote(null);
    try {
      await ask(cmd, { stream: x.stream, ...args });
    } catch (e) {
      setNote(`${x.label}: ${(e as Error).message}`);
    }
  }
  async function remove(x: Station) {
    p.setOff(x.key, x.mac);
    mine.current.delete(x.stream);
    await p.hub.request('close', { stream: x.stream }).catch((e: Error) => setNote(`${x.label}: ${e.message}`));
  }

  // Every adapter here is in the Fleet but those switched off: opened one after another, since one may come back on another
  // bus as it opens (an 8812BU switched to USB 3)
  useEffect(() => {
    if (opening.current.size) return;
    const now = Date.now(), open = new Set([...st.current.stations.values()].filter((x) => x.open).map((x) => x.key));
    for (const [k, t] of tried.current) // (one that opened and is closed again, not by us)
      if (!t.why && !open.has(k) && !(k in p.off)) {
        if (now - t.at > SOON_MS) tried.current.delete(k);
        else tried.current.set(k, { n: t.n + 1, at: now, why: 'it stopped again' });
      }
    const off = [...st.current.stations.values()].find((x) => x.open && x.key && mine.current.has(x.stream) && (p.jobs[x.mac] === 'off' || p.off[x.key] === '')); // (on another bus now, or as it opened)
    if (off) return void remove(off);
    const next = p.devices.find((d) => {
      const k = devKey(d), t = tried.current.get(k);
      return d.can_open && !open.has(k) && !(k in p.off) && (!t || Date.now() - t.at > (t.n < TRIES ? AGAIN_MS : SELDOM_MS));
    });
    if (next) void add(next);
  });

  const stations = [...st.current.stations.values()];
  const fleet = stations.filter((x) => x.open);
  // Who does what: by MAC (the hub's plan goes by it: one without shows the spectrum), a node's adapter also while it is
  // away for a moment, so that a short dropout does not retune the others
  const held = stations.filter((x) => x.open || (x.node && Date.now() - (here.current.get(x.stream) ?? 0) < AWAY_MS)).sort((a, b) => +b.open - +a.open);
  const able = held.filter((x, i) => x.mac && held.findIndex((y) => y.mac === x.mac) === i).sort((a, b) => a.stream - b.stream);
  useEffect(() => {
    for (const x of fleet) here.current.set(x.stream, Date.now());
  });
  // The picture: the adapter it was started with stays on it; once that is gone, or none can, it closes
  const eyeMac = useRef('');
  const kept = able.find((x) => x.open && x.mac === eyeMac.current);
  const eye = p.watched === null || (eyeMac.current && !kept) ? undefined : kept && reaches(kept, p.watched) ? kept : watcher(able, p.jobs, p.want, p.watched);
  const watch: Watch | undefined = eye && p.watched !== null ? { stream: eye.stream, hz: p.watched, with: mates(able, p.jobs, p.want, p.watched, eye).map((s) => s.stream) } : undefined;
  const does = assign(able, p.jobs, p.want, watch);
  const steps = (s: Station) => {
    const d = does.get(s.stream);
    return d && 'centres' in d ? d.centres : null;
  };
  const shareOf = (s: Station) => (planEv.on ? planEv.assignments?.find((a) => a.stream === s.stream) : undefined);
  // An adapter's decoder is opened once the hub has it on the picture's centre at the rate the plan gave it, so the
  // picture starts once and not again at the new rate; once open it stays, whatever the plan says after
  const settled = (stream: number) => {
    const s = st.current.stations.get(stream), asked = s && planEv.adapters?.[s.mac];
    return !!s && !s.sweeping && typeof asked === 'object' && asked.fs === WATCH_FS && s.fs === shareOf(s)?.fs && s.centre === steps(s)?.[0];
  };
  const mergeKey = watch ? `${watch.stream}:${watch.hz}` : '', leadOpen = useRef('');
  const ready = !!watch && (leadOpen.current === mergeKey || settled(watch.stream));
  const mateTaps = useRef(new Map<number, { stop: () => void; key: string }>());
  const ripe = watch?.with.filter((s) => mateTaps.current.get(s)?.key === mergeKey || settled(s)) ?? [];
  const mateKey = `${watch?.with.join(',')} ${ripe.join(',')}`;
  useEffect(() => {
    eyeMac.current = eye?.mac ?? '';
    if (p.watched === null || eye) return;
    setNote('The picture closed: no adapter of this PC can show it now');
    p.setWatched(null);
  });
  const [tapStatus, setTapStatus] = useState<TapStatus | null>(null);
  const tapSink = useRef<((f: TapFrame) => void) | null>(null);
  const tapFrames = useCallback((s: ((f: TapFrame) => void) | null) => void (tapSink.current = s), []);
  const closePicture = useCallback(() => p.setWatched(null), []); // eslint-disable-line react-hooks/exhaustive-deps
  // A tap on one adapter: its watch id once the hub answers; stop() ends it, also one still asked for
  const openTap = (stream: number, freq: number, params: Record<string, unknown>, failed: (e: Error) => void) => {
    let id = -1, over = false;
    const end = () => void p.hub.request('tap', { stream, kind: 'video', freq: 0, watch: id }).catch(() => {}); // (gone with the adapter: fine)
    p.hub.request('tap', { stream, kind: 'video', freq, params }).then((r: { watch?: number }) => {
      id = r.watch ?? 0;
      if (over) end();
    }, (e: Error) => void (over || failed(e)));
    return { id: () => id, stop: () => void ((over = true), id >= 0 && end()) };
  };
  // The picture: the watcher's, merged with the others' (src/video.h: the same key; it alone sends the picture)
  useEffect(() => {
    if (!watch || !ready) return;
    const { stream, hz: freq } = watch;
    leadOpen.current = mergeKey;
    const tap = openTap(stream, freq, { merge: mergeKey, lead: true, comb: p.comb }, (e) => {
      setNote(`picture: ${e.message}`);
      p.setWatched(null);
    });
    const off = p.hub.subscribe({
      slot: stream,
      tap: (f) => void (f.watch === tap.id() && tapSink.current?.(f)),
      event: (e) => {
        const id = tap.id();
        if (e.type !== 'tap' || id < 0) return;
        if (e.watch > id || (e.watch === id && !e.on && e.state !== 'error')) p.setWatched(null); // (another window's now, or stopped there)
        else if (e.watch === id) setTapStatus(e);
      },
    });
    return () => {
      off();
      setTapStatus(null);
      tap.stop();
      leadOpen.current = ''; // (set again at once on a change of comb: ready was worked out with it)
    };
  }, [p.hub, watch?.stream, watch?.hz, p.comb, ready]); // eslint-disable-line react-hooks/exhaustive-deps
  // The others, each opened once settled and closed as it leaves, without touching the watcher's or each other's
  useEffect(() => {
    const m = mateTaps.current;
    return () => (m.forEach((t) => t.stop()), m.clear());
  }, [p.hub, mergeKey, p.comb]);
  useEffect(() => {
    const m = mateTaps.current;
    for (const [s, t] of m)
      if (!watch?.with.includes(s)) {
        t.stop();
        m.delete(s);
      }
    for (const s of ripe) if (watch && !m.has(s)) m.set(s, { ...openTap(s, watch.hz, { merge: mergeKey, comb: p.comb }, () => {}), key: mergeKey });
  }, [p.hub, mergeKey, mateKey, p.comb]); // eslint-disable-line react-hooks/exhaustive-deps
  const jobOf = (s: Station) => does.get(s.stream)?.job ?? 'spectrum';
  useEffect(() => {
    scanning.current = new Set(fleet.filter((s) => jobOf(s) === 'analog' || (jobOf(s) === 'watch' && s.stream === watch?.stream)).map((s) => s.stream)); // (as the finder: not the others merged into the picture)
    const most = Math.max(0, ...[...does.values()].map((d) => (d.job === 'analog' ? d.centres.length : 0)));
    p.analog.keep = Math.max(15, (2 * most * p.period) / 1e3);
  });
  // The spectrum sweep's channels: shared, and by MAC an adapter's own
  const chans = p.plan.chans ?? chansOf('5');
  const band = bandOfChans(chans); // (the shared ones')
  const who = p.plan.who;
  const spectrum = fleet.filter((s) => jobOf(s) === 'spectrum');
  const byMac = (m: string) => stations.find((x) => x.mac === m && x.open) ?? stations.find((x) => x.mac === m); // (moved to another stream: the open one)
  const tooMany = (c: number[]) => stretchesOfChans(c).length > 16; // (the hub's limit)
  const planWhy = tooMany(chans) || Object.values(who).some(tooMany) ? 'More than 16 separate stretches: pick neighbouring channels' : null;
  // The plan that puts all this to work, sent whenever it changes (not when the hub's differs: another window may have
  // set that one). Adapters that come and go the hub sees itself.
  const adapters = Object.fromEntries(able.flatMap((s): [string, unknown][] => {
    const c = steps(s), own = who[s.mac];
    if (c) return [[s.mac, jobOf(s) === 'watch' ? { centres: c, fs: WATCH_FS } : { centres: c }]];
    if (jobOf(s) === 'off') return [[s.mac, 'out']];
    return own?.length && !tooMany(own) ? [[s.mac, { stretches: stretchesOfChans(own) }]] : [];
  }));
  const shared = tooMany(chans) ? [] : stretchesOfChans(chans);
  const planArgs = shared.length || Object.values(adapters).some((a) => a !== 'out') ? { stretches: shared, period_ms: p.period, adapters } : { stop: true };
  const planKey = fleet.length ? JSON.stringify(planArgs) : '';
  useEffect(() => {
    if (!planKey) return;
    const t = window.setTimeout(() => p.hub.request('plan', JSON.parse(planKey)).catch((e: Error) => setNote(`plan: ${e.message}`)), 250);
    return () => window.clearTimeout(t);
  }, [planKey, link]); // eslint-disable-line react-hooks/exhaustive-deps
  // Those on a search are searched while they are where it is done, any other is told to stop. Asked once per change: its
  // settings event then says so.
  const views: LookView[] = able.filter((s) => jobOf(s) === 'elrs').map((s, slot) => ({
    slot, stream: s.stream, centre: s.centre, fs: s.fs, open: s.open, gapped: s.gapped, bands: s.bands, name: s.label.split(' · ').pop()!, host: s.label.split(' · ')[0],
    sweeping: s.sweeping, skipped: Math.round(s.skipped),
  }));
  const state = (k: 'elrs' | 'analog') => jobState(able, p.jobs, p.want, does, k, p.period);
  const listen: Listen = { views, elrs: state('elrs'), analog: state('analog'), either: eitherOr(able, p.jobs), top: Math.max(0, ...able.filter((s) => s.open && canWatch(s)).map((s) => s.top + REACH)) };
  // (compared here, not as the effect's dependency: the stations are no state of React's, and a render it throws away
  // would count as having told)
  useEffect(() => {
    const key = JSON.stringify(listen);
    if (key !== told.current) {
      told.current = key;
      p.setListen(listen);
    }
    for (const s of stations) {
      // (the analog finder on the picture's adapter, which keeps its channel lit, and not on the others merged into it:
      // 10 % of a core each)
      // ... and this PC's adapters on the picture make their rows from a share of the samples, as nodes do
      const job = jobOf(s), want: Look = job === 'analog' || (job === 'watch' && s.stream === watch?.stream) ? 'analog' : job === 'elrs' && !s.sweeping ? 'elrs' : 'off';
      const light = job === 'watch', key = `${want} ${light}`;
      if (!s.open || s.look === undefined || (s.look === want && (s.node || s.light === light))) asked.current.delete(s.stream);
      else if (asked.current.get(s.stream) !== key) {
        asked.current.set(s.stream, key);
        ask('dsp', { stream: s.stream, look: want, ...(s.node ? {} : { light }) }).catch((e: Error) => setNote(`${s.label}: ${e.message}`));
      }
    }
  });
  // a gapped share: how much of each step it samples (its link as it measured when it opened)
  const gappedText = (s: Station, a: PlanShare) => `gapped, ~${gappedPct(a.fs, s.usb3, s.shipUs)} % sampled`;
  const deafOf = (cs: number[], shares: PlanShare[]) => cs.filter((c) => !shares.some((a) => centre(c) >= a.lo && centre(c) <= a.hi)); // (past what they tune)
  const deafText = (cs: number[], a: PlanShare) => (deafOf(cs, [a]).length ? ` · ch ${chanRuns(deafOf(cs, [a]))} not heard` : '');
  // a Spectrum adapter on channels of its own (it starts from its share), or back on the shared ones
  const setOwn = (mac: string, own: boolean) => {
    const next = { ...who }, s = byMac(mac), a = s && shareOf(s);
    delete next[mac];
    if (own) {
      next[mac] = a && !a.own ? chans.filter((c) => centre(c) >= a.lo && centre(c) <= a.hi) : [];
      setPlanRow(mac);
      setDrawer(true);
    }
    p.setPlan({ who: Object.fromEntries(Object.entries(next).slice(-64)) }); // (the hub takes 64)
  };
  // the ranges offered: 6 GHz only with an adapter that hears it (here, or on a node), or one tuned there
  const at6 = fleet.some((x) => x.spanLo + x.spanHi > 2 * RANGES['6'].edge[0]);
  const ranges = rangesFor([...p.devices.map(bandsOf), ...fleet.map((x) => x.bands), ['2.4' as const]].flat(), at6 ? '6' : p.range);
  const offered: Range[] = [...ranges, ...(p.want.analog ? ['fpv' as const] : []), ...(p.want.analog && p.want.low ? ['fpvl' as const] : [])];
  // The sweep settings' rows: the shared channels, then each adapter on its own with what that gives
  const assigned = planEv.on ? planEv.assignments ?? [] : [];
  const sharing = spectrum.filter((x) => !who[x.mac]).length;
  const planRows: PlanRow[] = [
    { key: '', label: 'Shared', chans, warn: !sharing, sub: `${sharing || 'no'} adapter${sharing === 1 ? '' : 's'}` },
    ...Object.entries(who).map(([m, c]): PlanRow => {
      const s = byMac(m), a = s && assigned.find((x) => x.own && x.stream === s.stream), b = bandOfChans(c), k = a?.centres.length ?? 0;
      const sub = !c.length ? 'pick its channels'
        : !s?.open ? 'not in the Fleet now'
        : jobOf(s) !== 'spectrum' ? 'on another job now'
        : b && !s.bands.includes(b) ? `cannot hear these: it receives ${s.bands.join(' and ')} GHz only`
        : !a ? 'cannot take these channels'
        : `${k === 1 ? 'stares' : `${k} steps · every ${((k * p.period) / 1e3).toFixed(1)} s`}${a.gapped ? ` · ${gappedText(s, a)}` : ''}${deafText(c, a)}`;
      return { key: m, label: s?.label ?? m, colour: s && colourOf(s), chans: c, sub, warn: !c.length || !a };
    }),
  ];
  const under = (ch: number) => {
    const a = assigned.find((x) => !x.own && centre(ch) >= x.lo && centre(ch) <= x.hi), s = a && stations.find((x) => x.stream === a.stream);
    return s && colourOf(s);
  };
  const setChansOf = (key: string, c: number[]) => p.setPlan(key ? { who: { ...who, [key]: c } } : { chans: c });
  // the view goes to the sweep's channels when they are changed (not on entering); the range buttons change what is shown only
  const fitted = useRef<string | null>(null);
  useEffect(() => {
    const k = JSON.stringify([chans, who]), was = fitted.current;
    fitted.current = k;
    if (was === null || was === k) return;
    const r = fitRange([...shared, ...Object.values(who).flatMap(stretchesOfChans)].sort((x, y) => x[0] - y[0])) ?? fitRange(shared);
    if (r && r !== p.range) p.setRange(r);
  });
  // the keys App routes here (it knows when a focused control keeps them): Esc closes the sweep's settings
  useEffect(() => {
    p.setKeys({
      esc: () => { // the plan drawer, else an open pairing window (no node asking: the bar takes that Esc)
        if (drawer) return setDrawer(false), true;
        if (!pairing?.open || pairing.request) return false;
        void ask('pair', { open: false }).catch(() => {});
        return true;
      },
    });
    return () => p.setKeys(null);
  });
  // How the two compared adapters agree where both heard within the window: the median and spread of
  // A − B, apart for MHz where both hear a signal (6 dB over their own floor: what calibration is about)
  // and where both hear only noise (their noise floors: the receivers' own noise, not the input).
  const compare = () => {
    const pair = pairOf(diff);
    if (!pair) return null;
    const [a, b] = pair, now = Date.now(), win = age * 1000;
    const both: number[] = [];
    for (let k = 0; k < n; k++) if (now - a.at[k] < win && now - b.at[k] < win && Number.isFinite(a.val[k]) && Number.isFinite(b.val[k])) both.push(k);
    if (both.length < 5) return { a, b, cells: both.length, sig: null, noise: null };
    const q = (xs: number[], f: number) => [...xs].sort((x, y) => x - y)[Math.min(xs.length - 1, Math.floor(xs.length * f))];
    const fa = q(both.map((k) => a.val[k]), 0.2), fb = q(both.map((k) => b.val[k]), 0.2);
    const stat = (ks: number[]) => {
      if (ks.length < 3) return null;
      const ds = ks.map((k) => a.val[k] - b.val[k]);
      return { med: q(ds, 0.5), spread: q(ds, 0.75) - q(ds, 0.25), mhz: ks.length };
    };
    return {
      a, b, cells: both.length, floors: [fa, fb],
      sig: stat(both.filter((k) => a.val[k] > fa + 6 && b.val[k] > fb + 6)),
      noise: stat(both.filter((k) => a.val[k] < fa + 3 && b.val[k] < fb + 3)),
    };
  };
  const cmp = compare();
  const cmpGapped = cmp ? [shareOf(cmp.a)?.gapped && 'A', shareOf(cmp.b)?.gapped && 'B'].filter(Boolean).join(' and ') : ''; // (which of A / B)
  const dB = (x: number) => `${x >= 0 ? '+' : '−'}${Math.abs(x).toFixed(1)} dB`;

  // this PC's adapters that are not open: switched off, opening, or why not
  const inFleet = new Set(fleet.map((x) => x.key));
  const closed = p.devices.filter((d) => !inFleet.has(devKey(d)));
  const closedWhy = (d: Device) => {
    const k = devKey(d), t = tried.current.get(k);
    return k in p.off ? 'Off' : !d.can_open ? 'Not available: another program has it, or this user may not open it' : t?.why ? `Not open: ${t.why}` : 'Opening…';
  };
  const doing = (s: Station) => {
    if (!s.open) return s.detached ? 'Not connected' : 'Offline';
    const c = steps(s), a = shareOf(s), job = jobOf(s);
    if (watch && (watch.stream === s.stream || watch.with.includes(s.stream))) return `Analog · watching ${mhz(watch.hz, 0)} MHz`; // (merged: the same picture)
    if (c) return `${job === 'elrs' ? 'ELRS · ' : c.length > 1 ? 'Analog · scanning ' : 'Analog · '}${[...new Set([c[0], c[c.length - 1]])].map((f) => mhz(f, 0)).join('–')} MHz`;
    if (job === 'off') return 'Off';
    if (!a) return !who[s.mac] && band && !s.bands.includes(band) ? `Spectrum · it does not receive ${band} GHz` : 'Spectrum · no channels left for it';
    const what = a.own && who[s.mac] ? `ch ${chanRuns(who[s.mac])}${deafText(who[s.mac], a)}` : `${mhz(a.lo, 0)}–${mhz(a.hi, 0)} MHz`;
    return `Spectrum · ${a.centres.length > 1 ? 'sweeping ' : ''}${what}${a.gapped ? `, ${gappedText(s, a)}` : ''}`;
  };

  const list = shown();
  // joined nodes that lend no adapter (after a few seconds: it opens them as it joins)
  const idle = (pairing?.nodes ?? [])
    .map((n) => ({ ...n, seen: st.current.nodes.get(n.id) }))
    .filter((n) => n.up && n.seen?.up && Date.now() - n.seen.since > 5000 && !list.some((s) => s.node === n.id && !s.detached));
  return (
    <main className="smap fleet" aria-label="Fleet">
      <header className="vhead maphead">
        <span className="mtitle">Fleet</span>
        <span className="spacer" />
        <div className="seg" role="group" aria-label="Range">
          {offered.map((r) => (
            <button key={r} className={r === p.range ? 'on' : ''} aria-pressed={r === p.range} onClick={() => p.setRange(r)} title={RANGES[r].title}>
              {RANGES[r].label}
            </button>
          ))}
        </div>
      </header>
      {note && (
        <div className="strip" role="status">
          <span className="fleet-note">{note}</span>
          <button className="x" onClick={() => setNote(null)} title="Dismiss" aria-label="Dismiss the note">×</button>
        </div>
      )}
      {drawer && (
        <PlanDrawer rows={planRows} sel={who[planRow] ? planRow : ''} setSel={setPlanRow} setChans={setChansOf} presets={ranges}
          drop={(m) => setOwn(m, false)} add={(m) => setOwn(m, true)} sharing={sharing}
          adds={spectrum.filter((x) => x.mac && !who[x.mac]).map((x) => ({ key: x.mac, label: x.label, colour: colourOf(x) }))}
          under={under} period={p.period} why={planWhy} shares={assigned} deaf={assigned.some((a) => !a.own) ? deafOf(chans, assigned.filter((a) => !a.own)) : []}
          close={() => setDrawer(false)} />
      )}
      {p.sidebar && createPortal(
        <>
          <section className="sbgroup" aria-label="Plots">
            <h3>Plots</h3>
            <div className="kv">
              <span>Heard within</span>
              <Seg wide value={String(age)} options={AGES.map(([a, l]) => [String(a), l, `Show what was heard within ${l}`])} onChange={(a) => setAge(Number(a))} />
              <span>Lines</span>
              <span className="row">
                <button className={p.showAvg ? 'on' : ''} aria-pressed={p.showAvg} onClick={() => p.toggleTrace('avg')} title="The average per MHz, smoothed (Smoothing), in the colour of the adapter that gave it">average</button>
                <button className={p.showPeak ? 'on' : ''} aria-pressed={p.showPeak} onClick={() => p.toggleTrace('peak')} title={`The floating peak per MHz: held, sinking ${PEAK_DB_S} dB/s while heard, as the Single view's peak trace`}>peak</button>
                <button className={layers ? 'on' : ''} aria-pressed={layers} onClick={() => setLayers(!layers)} title="Each adapter's own line under the merged one">each</button>
              </span>
            </div>
          </section>
          <section className="sbgroup" aria-label="Spectrum sweep">
            <h3>Spectrum sweep</h3>
            <div className="kv">
              <span>Channels</span>
              <span className="row">
                {chans.length ? chanRuns(chans) : 'none'} <button aria-expanded={drawer} onClick={() => setDrawer(!drawer)}>Change…</button>
              </span>
              <span>Each step</span>
              <Seg wide value={String(p.period)} onChange={(x) => p.setPeriod(Number(x))} options={PERIODS.map((ms) => [String(ms), `${ms}`])}
                title="Milliseconds on each step: longer hears more of each channel, shorter comes back sooner" />
            </div>
            <span className="note">For the adapters whose job is Spectrum. The step time (ms) is the analog scan’s too.</span>
          </section>
        </>,
        p.sidebar,
      )}
      <div className={watch ? 'smap-plots band-plots watching' : 'smap-plots band-plots'}>
        {watch && <TapPanel key={watch.hz} watch={{ kind: 'video', freq: watch.hz }} status={tapStatus} frames={tapFrames} onClose={closePicture} comb={p.comb} setComb={p.setComb} />}
        <canvas ref={spRef} className="spectrum" onMouseMove={(e) => onMove(e, false)} onMouseLeave={() => setHover(null)} onClick={(e) => onClick(e, false)} />
        <canvas ref={lnRef} className="lanes" onMouseMove={(e) => onMove(e, true)} onMouseLeave={() => setHover(null)} onClick={(e) => onClick(e, true)} />
        {detail && (() => {
          const ds = st.current.stations.get(detail.stream);
          if (!ds) return null;
          const k = Math.floor((detail.freq - lo) / 1e6);
          const others = shown().filter((x) => x !== ds && k >= 0 && k < n && x.at[k] > 0);
          return (
            <div className="band-detail">
              <div className="band-detail-head">
                <b>{mhz(detail.freq, 1)} MHz</b> <span className="swatch" style={{ background: colourOf(ds) }} /> {ds.label}
                <span className="muted"> · live, full resolution{ds.sweeping ? ' · while its sweep is on this step' : ''}</span>
                {others.map((x) => (
                  <button key={x.stream} onClick={() => setDetail({ ...detail, stream: x.stream })} title={`The same frequency from ${x.label}`}>
                    <span className="swatch" style={{ background: colourOf(x) }} /> {x.label}
                  </button>
                ))}
                <button onClick={() => setDetail(null)} title="Close the detail">×</button>
              </div>
              <BandDetail hub={p.hub} stream={ds.stream} freq={detail.freq} label={ds.label} colour={colourOf(ds)} wfMode={p.wfMode} smooth={p.smooth} scale={p.scale} />
            </div>
          );
        })()}
        {cmp && (
          <div className="band-compare">
            <b>A − B</b> <span className="swatch" style={{ background: colourOf(cmp.a) }} /> {cmp.a.label} − <span className="swatch" style={{ background: colourOf(cmp.b) }} /> {cmp.b.label}
            {cmp.cells < 5 ? (
              <span className="muted"> · not enough MHz heard by both yet ({cmp.cells})</span>
            ) : (
              <>
                {' · '}
                <span title="MHz where both heard a signal 6 dB over their own noise floor: how far apart their levels are (a calibration offset)">
                  signals {cmp.sig ? `${dB(cmp.sig.med)} (spread ${cmp.sig.spread.toFixed(1)} dB over ${cmp.sig.mhz} MHz)` : 'none heard by both'}
                </span>
                {' · '}
                <span title="MHz where both heard only noise: the difference of their noise floors (each receiver's own noise)">
                  noise floor {cmp.noise ? `${dB(cmp.noise.med)} (over ${cmp.noise.mhz} MHz)` : '—'}
                </span>
                {cmp.a.fs > 0 && cmp.b.fs > 0 && cmp.a.fs !== cmp.b.fs && (
                  <span className="amber" title="Signals compare across spans; noise floors do not: an 8812BU's floor per MHz is about 1, 2 and 5 dB higher at 20, 10 and 5 MS/s than at 40 (docs/MULTISTATION.md)">
                    {' · '}spans differ ({cmp.a.fs / 1e6} / {cmp.b.fs / 1e6} MHz): the narrower one's noise floor is higher
                  </span>
                )}
                {cmpGapped && (
                  <span className="amber" title={GAPPED_TITLE}>
                    {' · '}{cmpGapped} gapped: bursty signals read low or missing
                  </span>
                )}
                {cmp.a.gainSet && cmp.b.gainSet && cmp.a.gainSet !== cmp.b.gainSet && (
                  <span className="amber" title="A gain setting is a step of the chip's gain table, not exact dB: steps of 10 dB measured 6 to 12 dB on an 8812BU and up to 43 dB on an 8812CU (docs/MULTISTATION.md). Levels compare only at the same setting.">
                    {' · '}gain settings differ ({cmp.a.gainSet} / {cmp.b.gainSet}): levels do not compare
                  </span>
                )}
                {!levelsCompare(cmp.a, cmp.b) && (
                  <span className="amber" title="Each receiver's gain counts from its own lowest gain: at the same setting an MT7922 read 5 to 25 dB lower than an 8812BU, by band and gain (docs/MULTISTATION.md)">
                    {' · '}a MediaTek card and another receiver: levels do not compare
                  </span>
                )}
              </>
            )}
          </div>
        )}
        <table className="band-stations">
          <thead>
            <tr>
              <th />
              <th>Adapter</th>
              <th>Doing</th>
              <th title="Auto: it does what the switches of Look for need, else it shows the spectrum">Job</th>
              <th />
            </tr>
          </thead>
          <tbody>
            {[...stations].filter((s) => s.open || (s.node && list.includes(s))).sort((a, b) => a.stream - b.stream).map((s) => {
              const c = p.jobs[s.mac] === 'off' ? undefined : colourOf(s), open = more === `${s.stream}`, picked = diff[0] === s.stream ? diff[1] : null;
              return (
                <Fragment key={s.stream}>
                  <tr className={open ? 'sel' : undefined}>
                    <td>{c && <span className="swatch" style={{ background: c }} />}</td>
                    <td>{s.label}</td>
                    <td title={shareOf(s)?.gapped ? GAPPED_TITLE : undefined}>{doing(s)}</td>
                    <td>
                      {s.mac && s.open && (
                        <select aria-label={`${s.label}: job`} value={p.jobs[s.mac] ?? 'auto'}
                          onChange={(e) => {
                            if (s === eye) p.setWatched(null);
                            if (e.target.value === 'off' && s.key) void remove(s);
                            else p.setJob(s.mac, e.target.value as Job | 'auto');
                          }}>
                          {JOBS.map(([j, l]) => (
                            <option key={j} value={j} disabled={(j === 'elrs' && !canElrs(s)) || (j === 'analog' && !canScan(s))}>{l}</option>
                          ))}
                        </select>
                      )}
                    </td>
                    <td>
                      <button aria-expanded={open} aria-label={`${s.label}: more settings`} onClick={() => setMore(open ? '' : `${s.stream}`)}>More {open ? '▴' : '▾'}</button>
                    </td>
                  </tr>
                  {open && (
                    <tr className="sel more">
                      <td />
                      <td colSpan={4}>
                        <span className="muted">{s.detail}{s.last ? ` · heard ${Math.round((Date.now() - s.last) / 1000) || 'now'}${Date.now() - s.last >= 500 ? ' s ago' : ''}` : ''}</span>
                        <div className="row">
                          {s.open && s.gainSet && (
                            <button className={s.gainSet === 'AGC' ? 'on' : ''} aria-pressed={s.gainSet === 'AGC'} disabled={s.sweeping && s.gainSet !== 'AGC'} onClick={() => tell(s, 'set', { agc: s.gainSet !== 'AGC' })}
                              title={s.sweeping && s.gainSet !== 'AGC' ? 'Not while it sweeps: the gain would change from step to step' : "The adapter sets its gain itself. Off: back to its fixed gain. With AGC on, its levels do not compare with the other adapters'"}>
                              AGC
                            </button>
                          )}
                          {s.node && s.open && s.light !== undefined && (
                            <button className={s.light ? '' : 'on'} aria-pressed={!s.light} onClick={() => tell(s, 'dsp', { light: !s.light })}
                              title="Use every sample for its picture, not an even share of them: short bursts are not missed, for more CPU on the node (until the node restarts)">
                              Full receive
                            </button>
                          )}
                          {list.length > 1 && (
                            <label title="A lane with this adapter minus another, where both heard within the window">
                              Difference from{' '}
                              <select value={picked ?? ''} onChange={(e) => setDiff(e.target.value ? [s.stream, Number(e.target.value)] : [null, null])}>
                                <option value="">none</option>
                                {list.filter((x) => x !== s).map((x) => <option key={x.stream} value={x.stream}>{x.label}</option>)}
                              </select>
                            </label>
                          )}
                          {s.mac && jobOf(s) === 'spectrum' && (
                            <label>
                              Spectrum channels{' '}
                              <select value={who[s.mac] ? 'own' : ''} onChange={(e) => setOwn(s.mac, !!e.target.value)}>
                                <option value="">shared</option>
                                <option value="own">its own…</option>
                              </select>
                            </label>
                          )}
                          {s.node && paired?.has(s.node) && <ForgetButton id={s.node} name={s.label.split(' · ')[0]} label="Forget node" ask={ask} />}
                        </div>
                      </td>
                    </tr>
                  )}
                </Fragment>
              );
            })}
            {closed.map((d) => {
              const k = devKey(d), off = k in p.off;
              return (
                <tr key={k}>
                  <td />
                  <td>this PC · {devLabel(d)}</td>
                  <td className={off || !tried.current.get(k)?.why ? 'muted' : 'amber'}>{closedWhy(d)}</td>
                  <td>
                    {(d.can_open || off) && (
                      <select aria-label={`${devLabel(d)}: job`} value={off ? 'off' : 'auto'} onChange={(e) => (tried.current.delete(k), e.target.value === 'off' ? p.setOff(k, '') : p.setOff(k))}>
                        <option value="auto">Auto</option>
                        <option value="off">Off</option>
                      </select>
                    )}
                  </td>
                  <td />
                </tr>
              );
            })}
            {idle.map((n) => {
              const d = n.seen?.devices ?? -1;
              return (
                <tr key={`node-${n.id}`}>
                  <td />
                  <td>
                    {n.name} <small className="muted">joined · {n.host} · no adapter lent</small>
                  </td>
                  <td colSpan={2} className="muted">
                    {d === 0 ? (
                      'No adapter plugged in on it.'
                    ) : (
                      <>
                        {d > 0 ? `${d} plugged in, none opened` : 'None opened'}: on the node, <code>wsdr-node logs</code>
                      </>
                    )}
                  </td>
                  <td>
                    <ForgetButton id={n.id} name={n.name} label="Forget node" ask={ask} />
                  </td>
                </tr>
              );
            })}
            <tr className="fleet-add">
              <td />
              <td colSpan={4}>
                {!stations.some((s) => s.open) && !closed.length && !idle.length && <span className="muted">No adapter on this PC. Plug one in, or add a node. </span>}
                <PairRow pairing={pairing} ask={ask} />
              </td>
            </tr>
          </tbody>
        </table>
        {hover && (
          <div className="smap-hover" style={hover.left ? { right: `calc(100% - ${hover.x - 12}px)`, top: hover.y + 12 } : { left: hover.x + 12, top: hover.y + 12 }}>
            {hover.text}
          </div>
        )}
      </div>
    </main>
  );
}

// A node as its {"type":"node"} events tell: up since when, and how many adapters it has (-1: not told)
type NodeSeen = { up: boolean; since: number; devices: number };

// The hub's {"type":"pairing"} event (lan.h)
export type Pairing = {
  open: boolean; until_ms?: number; // the window, and when it closes (wall clock)
  addrs?: string[]; // while open: this PC's LAN addresses (a node on another network dials one)
  nodes: { id: string; name: string; up: boolean; host: string }[]; // paired (host: while up)
  request: { node: string; name: string; host: string; code: string; accepted: boolean } | null; // code: the hub's own
  result: { what: 'paired' | 'refused' | 'left' | 'timeout' | 'ended' | 'closed'; name: string; at_ms: number } | null; // the last outcome
  stranger: { name: string; host: string; at_ms: number } | null; // the last node that tried to join, not paired here
};
export type Ask = (cmd: string, args: Record<string, unknown>) => Promise<unknown>;

// m:ss to t (wall clock ms)
const timeLeft = (t?: number) => {
  const s = t ? Math.max(0, Math.round((t - Date.now()) / 1000)) : 0;
  return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`;
};

// What to run on the node, and with this PC's address from another network
function PairCmd(p: { addrs?: string[] }) {
  return (
    <>
      on the node: <code>sudo wsdr-node pair</code>
      {!!p.addrs?.length && (
        <>
          {' '}(on another network: <code>sudo wsdr-node pair {p.addrs[0]}</code>
          {p.addrs.length > 1 && <> or {p.addrs.slice(1).join(' or ')}</>})
        </>
      )}
    </>
  );
}

// Pairing under the top bar: a node asking to join, in every mode (its code, this PC's own; Pair / Refuse);
// outside Fleet also the window while open and the outcome for 10 s (Fleet's pair row shows those). Esc
// in it refuses, or cancels an open window. Pair waits 1 s after a code shows (a click meant for what the
// bar pushed down does not pair).
export function PairBar(p: { pairing: Pairing; ask: Ask; fleet: boolean }) {
  const [err, setErr] = useState('');
  const [, setTick] = useState(0);
  const [readyCode, setReadyCode] = useState(''); // the code Pair is enabled for (1 s after it showed)
  const before = useRef<EventTarget | null>(null); // where the focus was before it came into the bar
  const v = p.pairing, r = v.request;
  useEffect(() => {
    const id = setInterval(() => setTick((x) => x + 1), 1000); // (the time left, the outcome's 10 s)
    return () => clearInterval(id);
  }, []);
  useEffect(() => {
    setErr(''); // (another request: the last one's error goes)
    const code = r?.code ?? '';
    const t = setTimeout(() => setReadyCode(code), 1000);
    return () => clearTimeout(t);
  }, [r?.code]);
  const send = (args: Record<string, unknown>) => {
    setErr('');
    void p.ask('pair', args).catch((e: Error) => setErr(e.message));
  };
  const result = v.result && Date.now() - v.result.at_ms < 10000 ? RESULT[v.result.what]?.(v.result.name) : '';
  const shown = !!r || (!p.fleet && (v.open || !!result));
  useEffect(() => {
    if (shown) return;
    if (before.current instanceof HTMLElement && document.activeElement === document.body) before.current.focus(); // (its button went)
    before.current = null;
  }, [shown]);
  if (!shown) return null;
  return (
    <div className="pair-bar" role="region" aria-label="Pairing a node"
      onFocus={(e) => void (before.current ??= e.relatedTarget)}
      onKeyDown={(e) => {
        if (e.key !== 'Escape') return;
        if (r && !r.accepted) send({ node: r.node, accept: false });
        else if (!r && v.open) send({ open: false });
        else return; // (nothing here for it: the app's Esc)
        e.stopPropagation();
      }}>
      {r && !r.accepted ? (
        <>
          <span role="alert">
            {r.name} ({r.host}) asks to join this PC&apos;s fleet · code <b className="pair-code">{r.code.slice(0, 3)} {r.code.slice(3)}</b> ·
            Pair if the node shows the same
          </span>
          {v.open && <span className="muted">{timeLeft(v.until_ms)} left</span>}
          <button className="on" disabled={readyCode !== r.code} onClick={() => send({ node: r.node, accept: true })}>Pair</button>
          <button onClick={() => send({ node: r.node, accept: false })}>Refuse</button>
        </>
      ) : r ? (
        <span className="muted">Pairing {r.name}…</span>
      ) : (
        <>
          {result && <span className="muted">{result}</span>}
          {v.open && (
            <>
              <span className="muted">
                Pairing open · {timeLeft(v.until_ms)} left · <PairCmd addrs={v.addrs} />
              </span>
              <button onClick={() => send({ open: false })} title="Stop pairing (Esc)">Cancel</button>
            </>
          )}
        </>
      )}
      {err && <span className="amber">{err}</span>}
    </div>
  );
}

// Forget a paired node, asking once (Yes / No)
function ForgetButton(p: { id: string; name: string; label: string; ask: Ask }) {
  const [confirm, setConfirm] = useState(false), [err, setErr] = useState('');
  if (!confirm)
    return (
      <button onClick={() => setConfirm(true)} title="Unpair it: it leaves the fleet with all its adapters and cannot join again until it is paired again">
        {p.label}
      </button>
    );
  return (
    <span onKeyDown={(e) => e.key === 'Escape' && (e.stopPropagation(), setConfirm(false))}>
      <span className="amber">{err || `Forget ${p.name}? `}</span>
      <button onClick={() => void p.ask('forget', { node: p.id }).then(() => setConfirm(false), (e: Error) => setErr(e.message))}>Yes</button>
      <button autoFocus onClick={() => setConfirm(false)}>No</button>
    </span>
  );
}

// The table foot's pairing: Add a node; while open, what to run on the node and the time left; a node
// asking, with the code this hub derived (the node prints its own: the same code, no one between); the
// last outcome for a while; paired nodes that are offline, to forget.
const RESULT: Record<string, (n: string) => string> = {
  paired: (n) => `Paired with ${n}.`,
  refused: (n) => `Refused ${n}.`,
  left: (n) => `${n} left before pairing.`,
  timeout: (n) => `Time ran out before ${n} was paired.`,
  ended: () => 'Pairing closed.',
  closed: () => "Pairing closed: no node asked. If one tried: open TCP 8090 in this PC's firewall.",
};
function PairRow(p: { pairing: Pairing | null; ask: Ask }) {
  const [err, setErr] = useState('');
  const v = p.pairing, r = v?.request;
  const send = (args: Record<string, unknown>) => {
    setErr('');
    void p.ask('pair', args).catch((e: Error) => setErr(e.message));
  };
  const offline = v?.nodes.filter((n) => !n.up) ?? [];
  const clock = timeLeft(v?.until_ms);
  const result = v?.result && Date.now() - v.result.at_ms < 10000 ? RESULT[v.result.what]?.(v.result.name) : '';
  // a node that tried to join, not paired here: for a minute, while pairing is not open (open, the row says what to run)
  const stranger = v?.stranger && !v.open && Date.now() - v.stranger.at_ms < 60000 ? v.stranger : null;
  return (
    <div className="pair-row" onKeyDown={(e) => e.key === 'Escape' && v?.open && !r && (e.stopPropagation(), send({ open: false }))}>
      <span aria-live="polite">
        {r && !r.accepted ? (
          <span className="amber">{r.name} asks to join: answer in the bar above. </span>
        ) : r ? (
          <span className="muted">Pairing {r.name}…</span>
        ) : err ? (
          <span className="amber">{err[0].toUpperCase() + err.slice(1)} </span>
        ) : result ? (
          <span className="muted">{result} </span>
        ) : null}
      </span>
      {r ? null : v?.open ? (
        <>
          <span className="muted">
            Pairing open · {clock} left · <PairCmd addrs={v.addrs} />{' '}
          </span>
          <button onClick={() => send({ open: false })} title="Stop pairing (Esc)">Cancel</button>
        </>
      ) : (
        <button onClick={() => send({ open: true })}
          title="Pair a Linux host or board that runs wsdr-node (docs/NODE.md): press this, then on it run sudo wsdr-node pair. This PC then listens for nodes on TCP/UDP 8090 on the LAN.">
          Add a node
        </button>
      )}
      <span aria-live="polite">
        {stranger && (
          <span className="amber">
            {' '}· {stranger.name} ({stranger.host}) is not paired with this PC: to pair it, Add a node, then on it run{' '}
            <code>sudo wsdr-node pair</code>
          </span>
        )}
      </span>
      {offline.length > 0 && (
        <span className="muted">
          {' '}· Paired, offline: {offline.map((n, i) => (
            <span key={n.id}>
              {i > 0 && ', '}
              {n.name} <ForgetButton id={n.id} name={n.name} label="Forget" ask={p.ask} />
            </span>
          ))}
        </span>
      )}
    </div>
  );
}
