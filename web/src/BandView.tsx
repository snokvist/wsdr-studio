// SPDX-License-Identifier: GPL-2.0-only
// Fleet: the whole range from every adapter of the fleet: this PC's adapters added to it (streams 2-15,
// never views A and B) and the hub's nodes' (16+) (docs/MULTISTATION.md step 6). Leaving it closes it
// down: the plan stops and this PC's fleet adapters close (they open again on coming back).
// Built from every live row of every fleet stream, as Panorama is (a sweeping
// adapter's part moves with it, a staring one's updates at its row rate; the first 80 ms after a retune
// are left out, as the server's step rows do): each adapter keeps the newest value of each MHz, smoothed
// across rows like the other views' average, and when it was heard, shaded by age, and a floating peak
// of each MHz (the peak detector's, held, sinking PEAK_DB_S while heard, as the Single view's peak
// trace; a swept part holds while its adapter is elsewhere). A
// MHz's value is the power in that MHz (its bins summed, so adapters with other bin widths agree) with
// the adapter's fixed gain taken off: dB per MHz at the input, comparable between adapters to within
// their calibration (not done: a few dB between units). With AGC on the gain is unknown and stays in.
// Above, the merged spectrum (the max over adapters heard within the age window) and, as layers, each
// adapter's own line. Below, one lane per adapter, the merged lane on top and, for two picked adapters
// on the same channels, the difference A − B. The adapters sweep by the planner (Plan: the hub shares the
// picked channels between them, planner.h; PlanDrawer.tsx sets them); otherwise each stares where it was opened or left.
import { useEffect, useLayoutEffect, useRef, useState, type MouseEvent } from 'react';
import { RANGES, chanRuns, chansOf, fitRange, freqAt, pos, stretchesOfChans, sweepPlan, type Range } from './bands';
import { TURBO } from './colormap';
import { VIEWS, type Hub } from './hub';
import type { Device } from './protocol';
import { centre } from './channels';
import { bandOfChans, chipNotchHalf, devKey, gappedPct, jaguar3, devLabel, mhz, type Prefs, type Scale } from './util';
import { BandDetail } from './BandDetail';
import { PlanDrawer, type PlanPreview, type PlanRow, type PlanShare } from './PlanDrawer';

const AXIS_W = 46; // CSS px gutter on the left, as the other plots (the band ruler above lines up with it)
const TOP = 32; // (room under the caption for the plan's share bars)
const AXIS_H = 22;
const LANE_H = 16;
const GAPPED_TITLE = 'Takes its span in short slices: covers its share as fast, but samples only part of each step. Short bursts can be missed.';
const EDGE = 0.4375; // the share of a step's span each side of its centre that is kept (its edges roll off)
const COLOURS = ['#e6b450', '#59c2ff', '#aad94c', '#f07178', '#d2a6ff', '#95e6cb', '#ffb454', '#ff8f40'];
const AGES: [number, string][] = [[10, '10 s'], [60, '1 min'], [300, '5 min']];

// An adapter that sweeps (or may): stream at this hub, who it is, and what it has heard.
type PlanEvent = {
  on: boolean; version?: number; period_ms?: number; revisit_s?: number; stretches?: [number, number][]; chans?: number[];
  adapters?: Record<string, 'out' | { stretches: [number, number][]; chans: number[] }>; assignments?: PlanShare[];
};
type PlanMode = 'split' | 'own' | 'out';
const MODE_TITLE: Record<PlanMode, string> = {
  split: 'It takes a share of the split\'s channels',
  own: 'It sweeps channels of its own (set in Plan ▾)',
  out: 'Left out of the plan',
};
type Station = {
  stream: number; label: string; detail: string; mac: string; open: boolean;
  bands: string[]; // what its front end receives (caps; the 8812EU: 5 GHz only)
  key: string; // this PC's adapter: its bus-port ('' on a node)
  node: string; // the node it is on ('' on this PC)
  detached: boolean; // its adapter left (it is on no node now)
  val: Float32Array; at: Float64Array; // per MHz of the range: newest dBFS (NaN: never) and when (ms since the epoch)
  last: number; sweeping: boolean; gain: number; // dB taken off (its fixed gain; 0 with AGC)
  // the last row's capture time (UTC s, the station's own clock), first bin and antenna: the other
  // antenna's row of the same samples matches the first two, not the third
  rowT: number; rowF0: number; rowPath: number; lastWhen: number;
  prev: Float32Array; // per MHz: the smoothed value before this row's samples (the other antenna's row starts from it too)
  pk: Float32Array; // per MHz: the floating peak
  run: string; runAt: number; // the run (gen:step) of the last row and when it started (ms): a retune starts a new one
  fs: number; // its span now (Hz; 0 unknown)
  gainSet: string; // its gain setting as set ('AGC' or 'N dB'; '' unknown): levels compare only at the same one
  cu: boolean; usb3: boolean; shipUs: number; // 8822C / 8822E (a centre notch in its gapped spans); its link (caps)
};

const SETTLE_MS = 80; // a retune's transient (the server's StepHold.kSettle_s)
// How fast a held peak sinks while its MHz is heard (the Single view's: 0.4 dB a row at 25 rows/s); it
// sinks by the time between rows, at most ROW_MAX_MS a row (a revisit is one row, not the time away)
const PEAK_DB_S = 10, ROW_MAX_MS = 100;

// Auto scale: a new peak widens it at once; otherwise it moves only when the fit has been 10 dB or more
// off for this long (live rows refit it many times a second, which made the axis jump)
const REFIT_MS = 3000;

export type FleetKeys = { space: () => void; esc: () => boolean }; // esc: whether it closed something

export function BandView(p: {
  hub: Hub; pairing: Pairing | null; range: Range; setRange: (r: Range) => void; wfMode: 'max' | 'avg'; smooth: number;
  period: number; setPeriod: (ms: number) => void; // the plan's step time
  plan: Prefs['fleetPlan']; setPlan: (x: Partial<Prefs['fleetPlan']>) => void; // the plan's channels and who sits out
  setKeys: (k: FleetKeys | null) => void; // what App's shortcuts call here
  scale: Scale | null; // the user's scale; null: Auto
  showAvg: boolean; showPeak: boolean; toggleTrace: (t: 'avg' | 'peak') => void; // the traces (shared with the other views)
  devices: Device[]; // this PC's adapters
  fleetLocal: string[]; updateFleetLocal: (f: (k: string[]) => string[]) => void; // which of them are in the fleet (bus-port)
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
  const [drawer, setDrawer] = useState(false); // the plan's settings shown
  const [preview, setPreview] = useState<PlanPreview | null>(null);
  const [planRow, setPlanRow] = useState(''); // the drawer's picked row: '' the split, else an adapter's MAC
  const opts = useRef({ age, layers, diff, wfMode: p.wfMode, smooth: p.smooth });
  const planRef = useRef<PlanEvent>({ on: false });
  const drawRef = useRef<() => void>(() => {});
  const opening = useRef(new Map<number, string>()); // stream -> adapter an Add is opening (not open yet: neither picked again)
  const mine = useRef(new Set<number>()); // the streams this view opened: leaving closes these (not another window's or a script's)
  const gone = useRef(false); // left: an open still in flight is closed when it lands
  const coverRef = useRef({ v: 0, t: 0 }); // the coverage readout's stalest age, held 3 s (it does not flicker)
  const fitRef = useRef<{ dbMin: number; dbMax: number; off: number } | null>(null); // Auto's scale now; off: since when the fit is away
  useEffect(() => {
    opts.current = { age, layers, diff, wfMode: p.wfMode, smooth: p.smooth };
    requestDraw();
  });

  const station = (stream: number): Station => {
    const m = st.current.stations;
    let s = m.get(stream);
    if (!s) {
      s = { stream, label: `stream ${stream}`, detail: '', mac: '', key: '', open: false, bands: ['2.4', '5'], val: new Float32Array(n).fill(NaN), at: new Float64Array(n), last: 0, sweeping: false, gain: 0, rowT: NaN, rowF0: NaN, rowPath: -1, lastWhen: 0, prev: new Float32Array(n).fill(NaN), pk: new Float32Array(n).fill(NaN), run: '', runAt: 0, fs: 0, gainSet: '', cu: false, usb3: false, shipUs: 0, node: '', detached: false };
      m.set(stream, s);
    }
    return s;
  };

  // a new range: nothing heard yet on it
  useLayoutEffect(() => {
    for (const s of st.current.stations.values()) {
      s.val = new Float32Array(n).fill(NaN);
      s.prev = new Float32Array(n).fill(NaN);
      s.pk = new Float32Array(n).fill(NaN);
      s.at = new Float64Array(n);
    }
    fitRef.current = null;
    requestDraw();
  }, [p.range]); // eslint-disable-line react-hooks/exhaustive-deps

  useEffect(
    () =>
      p.hub.subscribe({
        slot: null,
        any: (r) => {
          if (r.slot < VIEWS) return; // (views A and B are never the fleet's)
          const s = station(r.slot);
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
          // (a gapped run's banks are separate captures, each taken after the restart that retuned it: a short
          // step's only row, which a slow node sends once per step, must not be dropped as the transient)
          if (!r.gapped && when - s.runAt < SETTLE_MS) return;
          // the average smoothed across this run's rows, as the other views'
          const sm = opts.current.smooth;
          // the MHz cells this row covers: the mean linear power of its bins there (average and peak
          // detector), times bins per MHz (a cell the kept part covers only partly counts as whole), in
          // dB, less the gain
          // (bins run up in frequency, so a row's cells come in order: one running sum, no map)
          const perMhz = 10 * Math.log10(1e6 / r.df);
          let k = -1, lin = 0, linPk = 0, cnt = 0;
          const cell = () => {
            if (cnt) put(k, lin, linPk, cnt);
            lin = linPk = cnt = 0;
          };
          const put = (k: number, lin: number, linPk: number, cnt: number) => {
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
            const v = Number.isFinite(s.prev[k]) ? sm * s.prev[k] + (1 - sm) * raw : raw;
            if (!(s.val[k] >= v)) s.val[k] = v; // (both antennas: the max)
          };
          // (an 8822C's gapped span has a notch at its centre, which the Single view shades: left out, so a
          // sweep of such steps does not put a dip in every step)
          const notch = chipNotchHalf(s.cu, r, fs);
          for (let i = 0; i < r.bins; i++) {
            const f = r.f0 + i * r.df;
            if (Math.abs(f - c) > EDGE * fs || Math.abs(f - c) < notch) continue;
            const kk = Math.floor((f - lo) / 1e6);
            if (kk < 0 || kk >= n || !Number.isFinite(r.avg[i]) || !Number.isFinite(r.max[i])) continue;
            if (kk !== k) {
              cell();
              k = kk;
            }
            lin += 10 ** (r.avg[i] / 10);
            linPk += 10 ** (r.max[i] / 10);
            cnt++;
          }
          cell();
          s.rowT = r.tUtc;
          s.rowF0 = r.f0;
          s.rowPath = r.path;
          requestDraw();
        },
        // (each time the socket comes up: a reconnected client is a new one at the server)
        connection: (up) => void (up && p.hub.request('fleet', { watch: true }).catch(() => {})),
        event: (e) => {
          const t = st.current;
          if (e.type === 'plan') {
            setPlanEv(e);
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
          if (e.type === 'caps') {
            const s = station(e.slot);
            s.open = !!e.open;
            s.key = !e.node && e.open && e.bus >= 0 ? `${e.bus}-${e.port}` : '';
            s.node = e.node ?? '';
            s.detached = !e.open && !!e.detached;
            s.mac = e.mac ?? s.mac;
            s.bands = e.bands ?? (e.pid === 0xa81a ? ['5'] : ['2.4', '5']); // (a node of before caps had bands: the 8812EU)
            s.cu = jaguar3(e.chip ?? '');
            s.usb3 = !!e.superspeed;
            s.shipUs = e.ship_us ?? 0;
            // where, and which adapter: its chip and the end of its MAC (two of a kind told apart)
            const who = e.open && e.chip ? `${e.chip}${s.mac ? ` …${s.mac.slice(-5)}` : ''}` : `#${e.slot}`;
            s.label = `${e.node_name ?? e.node ?? 'this PC'} · ${who}`;
            s.detail = e.open ? [e.mac, !e.node && e.bus >= 0 ? `bus ${e.bus}` : '', `stream ${e.slot}`].filter(Boolean).join(' · ') : e.detached ? 'not on any node now' : 'no adapter open';
          } else if (e.type === 'settings' && e.rx) {
            const s = station(e.slot);
            s.gain = e.rx.agc ? 0 : e.rx.gain_db ?? 0;
            s.gainSet = e.rx.agc ? 'AGC' : `${e.rx.gain_db ?? 0} dB`;
            if (typeof e.rx.rate_sel === 'number') s.fs = 80e6 / 2 ** e.rx.rate_sel;
          } else if (e.type === 'status') {
            station(e.slot).sweeping = !!e.rx?.sweep;
          }
        },
      }),
    [p.hub, n, lo], // eslint-disable-line react-hooks/exhaustive-deps
  );
  // Leaving closes the fleet down: the plan stops (the hub's one plan: with two windows on one hub,
  // leaving Fleet in either stops it), the streams this view opened close (fleetLocal keeps them for
  // next time), and the hub's nodes stop sending rows if no other window shows the fleet.
  useEffect(() => {
    gone.current = false;
    return () => {
      gone.current = true;
      void p.hub.request('fleet', { watch: false }).catch(() => {});
      if (planRef.current.on) void p.hub.request('plan', { stop: true }).catch(() => {});
      for (const stream of mine.current) void p.hub.request('close', { stream }).catch(() => {});
      mine.current.clear();
    };
  }, [p.hub]);
  // ... and coming back opens this PC's fleet adapters again (once, when the adapter list is known; on
  // the stream each had, so a close still on its way runs first)
  const reopened = useRef(false);
  useEffect(() => {
    if (reopened.current || !p.devices.length) return;
    reopened.current = true;
    for (const d of p.devices) if (p.fleetLocal.includes(devKey(d))) void add(d);
  }, [p.devices]); // eslint-disable-line react-hooks/exhaustive-deps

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

  // Which stations are drawn: open ones, and any that has heard something.
  // A forgotten node's rows go (an offline one's stay: back, it takes them again).
  const paired = pairing ? new Set(pairing.nodes.map((n) => n.id)) : null;
  const shown = () =>
    [...st.current.stations.values()]
      .filter((s) => s.open || (s.at.some((x) => x > 0) && (!s.node || !paired || paired.has(s.node))))
      .sort((a, b) => a.stream - b.stream);
  // each station's colour by its place in the list: worked out once per draw (draw() calls this per pixel
  // column; shown() walks every station's MHz)
  const colours = useRef(new Map<number, string>());
  const colourOf = (s: Station) => colours.current.get(s.stream) ?? COLOURS[shown().indexOf(s) % COLOURS.length];

  // The merged value of MHz k: the max over stations heard within the age window (NaN: none).
  const mergedFrom = (list: Station[], k: number, now: number, win: number): [number, Station | null] => {
    let v = NaN, from: Station | null = null;
    for (const s of list)
      if (now - s.at[k] < win && !(v >= s.val[k])) {
        v = s.val[k];
        from = s;
      }
    return [v, from];
  };
  const merged = (list: Station[], k: number, now: number, win: number) => mergedFrom(list, k, now, win)[0];
  // The merged floating peak of MHz k: the max over stations heard within the window (NaN: none).
  const mergedPeak = (list: Station[], k: number, now: number, win: number) => {
    let v = NaN;
    for (const s of list) if (now - s.at[k] < win && !(v >= s.pk[k])) v = s.pk[k];
    return v;
  };
  // The two adapters compared: the two picked, or the only two there are.
  const pairOf = (list: Station[], d: [number | null, number | null]): [Station, Station] | null => {
    const m = st.current.stations;
    if (d[0] !== null && d[1] !== null && d[0] !== d[1]) {
      const a = m.get(d[0]), b = m.get(d[1]);
      return a && b ? [a, b] : null;
    }
    return d[0] === null && d[1] === null && list.length === 2 ? [list[0], list[1]] : null;
  };

  drawRef.current = draw;
  function draw() {
    const sp = spRef.current, ln = lnRef.current;
    if (!sp || !ln) return;
    const { age: ageS, layers: lay, diff: dif } = opts.current, win = ageS * 1000, now = Date.now();
    const list = shown();
    colours.current = new Map(list.map((s, i) => [s.stream, COLOURS[i % COLOURS.length]]));
    const pair = pairOf(list, dif);
    const lanes = 1 + list.length + (pair ? 1 : 0);
    ln.style.height = `${lanes * LANE_H}px`;
    const d = window.devicePixelRatio || 1;
    for (const c of [sp, ln]) {
      const w = Math.max(1, Math.round(c.clientWidth * d)), h = Math.max(1, Math.round(c.clientHeight * d));
      if (c.width !== w || c.height !== h) [c.width, c.height] = [w, h];
    }
    const L = Math.round(AXIS_W * d), w = Math.floor(sp.width - L);
    if (w <= 0) return;
    const groups = RANGES[p.range].groups;
    const col = new Int32Array(w); // the MHz under each pixel column (-1: between channel groups)
    for (let x = 0; x < w; x++) {
      const f = freqAt(p.range, (x + 0.5) / w);
      const inGroup = groups.some((g) => f >= centre(g.chans[0]) - g.half && f <= centre(g.chans[g.chans.length - 1]) + g.half);
      const k = Math.floor((f - lo) / 1e6);
      col[x] = inGroup && k >= 0 && k < n ? k : -1;
    }
    // the scale: from the merged floor to over its peak
    const all: number[] = [];
    let top = -Infinity; // (the highest trace drawn: the peak's when shown)
    for (let k = 0; k < n; k++) {
      const v = merged(list, k, now, win);
      if (Number.isFinite(v)) all.push(v), (top = Math.max(top, v));
      const pk = p.showPeak ? mergedPeak(list, k, now, win) : NaN;
      if (Number.isFinite(pk)) top = Math.max(top, pk);
    }
    all.sort((a, b) => a - b);
    let dbMin: number, dbMax: number;
    if (p.scale) {
      ({ dbMin, dbMax } = p.scale);
    } else {
      const fMin = all.length > 10 ? Math.floor((all[Math.floor(all.length * 0.2)] - 8) / 5) * 5 : -110;
      const fMax = all.length > 10 ? Math.max(fMin + 30, Math.ceil((top + 5) / 5) * 5) : -30;
      let f = fitRef.current;
      if (!f || all.length <= 10) {
        f = { dbMin: fMin, dbMax: fMax, off: 0 };
      } else if (fMax > f.dbMax) {
        f = { dbMin: Math.min(f.dbMin, fMin), dbMax: fMax, off: 0 }; // (a new peak: at once)
      } else if (Math.abs(fMin - f.dbMin) >= 10 || f.dbMax - fMax >= 10) {
        if (!f.off) f.off = now;
        else if (now - f.off > REFIT_MS) f = { dbMin: fMin, dbMax: fMax, off: 0 };
      } else {
        f.off = 0;
      }
      fitRef.current = f;
      ({ dbMin, dbMax } = f);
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
    // (the split's on one line, those on their own channels each on one above it: they may overlap)
    const pe = planRef.current;
    let ownN = 0;
    if (pe.on)
      for (const a of pe.assignments ?? []) {
        const s = st.current.stations.get(a.stream);
        if (!s || a.hi < lo || a.lo > hi) continue; // (one on the other band: not here)
        const x0 = L + w * pos(p.range, a.lo), x1 = L + w * pos(p.range, a.hi), up = a.own ? 1 + Math.min(2, ownN++) : 0;
        c.fillStyle = colourOf(s);
        c.fillRect(Math.round(x0), Math.round(T - (4 + 3 * up) * d), Math.max(1, Math.round(x1 - x0)), Math.round(2 * d));
      }
    // coverage: over the plan's stretches (a plan running) or the MHz any adapter has heard here, how long
    // ago the stalest was heard (the revisit time as it is) and how many were not heard within the window
    let stalest = 0, missed = 0, cells = 0;
    // (what is swept: the split's stretches if some adapter shares them, and each own adapter's; merged)
    const swept: [number, number][] = [];
    let split = false;
    for (const a of pe.on ? pe.assignments ?? [] : []) {
      const w = a.own ? pe.adapters?.[st.current.stations.get(a.stream)?.mac ?? ''] : undefined;
      if (w && w !== 'out') swept.push(...w.stretches);
      else if (!a.own && !split) split = !!swept.push(...(pe.stretches ?? []));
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
    const cover = !cells ? '' : missed
      ? ` · ${missed} of ${cells} MHz${planned ? ' of the plan' : ''} not heard within ${ageText}`
      : ` · every MHz${planned ? ' of the plan' : ''} heard ${coverRef.current.v < 300 ? 'continuously' : `at least every ${revisit} s`}`;
    c.textAlign = 'left';
    c.fillStyle = missed ? '#e0a95a' : '#8d99a8';
    c.fillText(list.length ? `dB per MHz, gain removed · merged over ${list.length} adapter${list.length > 1 ? 's' : ''}, heard within ${ageText}${cover}` : 'no adapter yet', L + 6 * d, 14 * d);

    // lanes: merged, each station (faded by age), the difference
    const g = ln.getContext('2d')!, lh = Math.round(LANE_H * d);
    g.fillStyle = '#0b0e13';
    g.fillRect(0, 0, ln.width, ln.height);
    const span = Math.max(1, dbMax - dbMin);
    const heat = (v: number) => TURBO[Math.max(0, Math.min(255, Math.round(30 + ((v - dbMin) * 225) / span)))];
    const img = g.createImageData(w, lh);
    const px = new Uint32Array(img.data.buffer);
    const lane = (row: number, valAt: (k: number) => [number, number] | null, label: string, swatch: string | null) => {
      for (let x = 0; x < w; x++) {
        const k = col[x], va = k < 0 ? null : valAt(k);
        let colour = k < 0 ? 0xff221a14 : 0xff1c1712; // between groups / not heard
        if (va && Number.isFinite(va[0])) {
          const fade = Math.max(0.2, 1 - (0.8 * va[1]) / win); // newest at full colour, at the window's end a fifth
          const t = heat(va[0]);
          const r = (t & 0xff) * fade, gg = ((t >> 8) & 0xff) * fade, b = ((t >> 16) & 0xff) * fade;
          colour = (0xff << 24) | (Math.round(b) << 16) | (Math.round(gg) << 8) | Math.round(r);
        }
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
        if (a && b && k >= 0 && now - a.at[k] < win && now - b.at[k] < win) {
          const t = Math.max(-1, Math.min(1, (a.val[k] - b.val[k]) / 12)); // ±12 dB to full colour
          const r = t > 0 ? 255 : Math.round(255 * (1 + t)), bl = t < 0 ? 255 : Math.round(255 * (1 - t)), gg = Math.round(255 * (1 - Math.abs(t)));
          colour = (0xff << 24) | (bl << 16) | (gg << 8) | r;
        }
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

  // This PC's adapter into the fleet: opened on the stream it last had (a reopen), else the lowest free
  // one 2-15, on the range's first step at its widest continuous span (a running plan takes it in at
  // once: the hub plans again). Kept by the key its caps give once open (an 8812BU switched to USB 3
  // comes back on another bus).
  async function add(d: Device) {
    setNote(null);
    const k = devKey(d), stations = [...st.current.stations.values()];
    let stream = stations.find((x) => x.key === k)?.stream ?? VIEWS;
    if (stream === VIEWS) {
      const used = new Set(stations.filter((x) => x.open).map((x) => x.stream));
      while (stream < 16 && (used.has(stream) || opening.current.has(stream))) stream++;
    }
    if (stream >= 16) return setNote('The fleet holds at most 14 of this PC\'s adapters');
    const plan = sweepPlan(p.range, d, false);
    if (!plan) return setNote(`${devLabel(d)}: cannot tune ${RANGES[p.range].label}`);
    opening.current.set(stream, k);
    try {
      await p.hub.request('open', { stream, pid: d.pid, bus: d.bus, port: d.port, freq: plan.centres[0], rate_sel: plan.rate_sel, wide: true });
      if (gone.current) return void p.hub.request('close', { stream }).catch(() => {}); // (left meanwhile)
      mine.current.add(stream);
      const now = st.current.stations.get(stream)?.key || k;
      p.updateFleetLocal((l) => [...l.filter((x) => x !== k && x !== now), now]);
    } catch (e) {
      setNote(`${devLabel(d)}: ${(e as Error).message}`);
    } finally {
      opening.current.delete(stream);
    }
  }
  async function remove(x: Station) {
    setNote(null);
    p.updateFleetLocal((l) => l.filter((k) => k !== x.key));
    mine.current.delete(x.stream);
    try {
      await p.hub.request('close', { stream: x.stream });
    } catch (e) {
      setNote(`${x.label}: ${(e as Error).message}`);
    }
  }

  // The plan's settings (prefs: ▶ Plan starts with the last ones) and whether they differ from the running
  // plan: the split's channels and, by MAC, each adapter left out or on channels of its own
  const chans = p.plan.chans ?? chansOf('5');
  const band = bandOfChans(chans); // (the split's)
  const stretches = stretchesOfChans(chans);
  const who = p.plan.who;
  const ownChans = Object.entries(who).filter((e): e is [string, number[]] => e[1] !== 'out');
  const stations = [...st.current.stations.values()];
  // (an adapter moved to another stream keeps its MAC: the open one)
  const byMac = (m: string) => stations.find((x) => x.mac === m && x.open) ?? stations.find((x) => x.mac === m);
  const nameOf = (m: string) => byMac(m)?.label ?? m;
  const planWhy = (() => {
    if (!chans.length && !ownChans.length) return 'Pick the channels to plan';
    if (stretches.length > 16) return `${stretches.length} separate stretches: the hub takes at most 16 (pick neighbouring channels)`;
    for (const [m, c] of ownChans) {
      if (!c.length) return `${nameOf(m)}: pick its channels, or put it back on split`;
      const k = stretchesOfChans(c).length;
      if (k > 16) return `${nameOf(m)}: ${k} separate stretches: the hub takes at most 16`;
    }
    return null;
  })();
  const adapters = Object.fromEntries(Object.entries(who).map(([m, w]) => [m, w === 'out' ? w : { stretches: stretchesOfChans(w), chans: w }]));
  const planArgs = { stretches, period_ms: p.period, adapters, chans };
  // the running plan's settings as the prefs hold them (the hub echoes them); compared in MAC order
  const evWho = Object.fromEntries(Object.entries(planEv.adapters ?? {}).map(([m, a]) => [m, a === 'out' ? a : a.chans])) as Prefs['fleetPlan']['who'];
  const sorted = (w: Prefs['fleetPlan']['who']) => Object.entries(w).sort(([x], [y]) => (x < y ? -1 : 1));
  const changed = planEv.on && JSON.stringify([chans, p.period, sorted(who)]) !== JSON.stringify([planEv.chans, planEv.period_ms, sorted(evWho)]);
  async function planCmd(args: Record<string, unknown>) {
    setNote(null);
    try {
      await p.hub.request('plan', args);
    } catch (e) {
      setNote(`plan: ${(e as Error).message}`);
    }
  }
  // (nothing to plan: the settings say why; chans: echoed by the hub, for Revert)
  const planStart = () => (planWhy ? setDrawer(true) : void planCmd(planArgs));
  const planToggle = () => (planEv.on ? void planCmd({ stop: true }) : planStart());
  const planRevert = () => {
    p.setPlan({ chans: planEv.chans ?? chans, who: evWho });
    if (planEv.period_ms) p.setPeriod(planEv.period_ms);
  };
  const shareOf = (s: Station) => (planEv.on ? planEv.assignments?.find((a) => a.stream === s.stream) : undefined);
  // a gapped share: how much of each step it samples (its link as it measured when it opened)
  const gappedText = (s: Station, a: PlanShare) => `gapped, ~${gappedPct(a.fs, s.usb3, s.shipUs)} % sampled`;
  // an adapter's part in the plan, by its MAC
  const modeOf = (mac: string): PlanMode => (who[mac] === 'out' ? 'out' : who[mac] ? 'own' : 'split');
  const setMode = (mac: string, m: PlanMode) => {
    const next = { ...who };
    delete next[mac];
    if (m === 'out') next[mac] = 'out';
    if (m === 'own') { // (it starts from its share of the split, running or previewed, else the channels it had)
      const s = byMac(mac), a = s && (shareOf(s) ?? preview?.assignments.find((x) => x.stream === s.stream)), had = evWho[mac];
      next[mac] = a && !a.own ? chans.filter((c) => centre(c) >= a.lo && centre(c) <= a.hi) : Array.isArray(had) ? had : [];
      setPlanRow(mac);
      setDrawer(true);
    }
    p.setPlan({ who: Object.fromEntries(Object.entries(next).slice(-64)) }); // (the hub takes 64)
  };
  const fleet = stations.filter((x) => x.open);
  // What the hub would do with these settings (a dry run of the same planner), while they are shown:
  // asked 200 ms after the last change, and of the answers only the newest counts (the step time
  // changes no share: the drawer works the revisit out itself)
  const previewSeq = useRef(0);
  const previewKey = JSON.stringify([stretches, adapters, fleet.map((x) => `${x.stream}:${x.mac}`)]);
  useEffect(() => {
    if (!drawer || planWhy) return; // (the last answer stays shown until the next comes: no flicker)
    const seq = ++previewSeq.current;
    const t = window.setTimeout(() => {
      p.hub.request('plan', { ...planArgs, dry_run: true }).then(
        (r: PlanPreview) => seq === previewSeq.current && setPreview({ able: r.able, assignments: r.assignments }),
        (e: Error) => seq === previewSeq.current && setPreview({ able: 0, assignments: [], error: e.message }),
      );
    }, 200);
    return () => window.clearTimeout(t);
  }, [drawer, previewKey]); // eslint-disable-line react-hooks/exhaustive-deps
  // The drawer's rows: the split, then each adapter on its own channels with what it gives (the preview's)
  const steps = (k: number) => (k === 1 ? 'stares' : `${k} steps · every ${((k * p.period) / 1e3).toFixed(1)} s`);
  const onSplit = fleet.filter((x) => !x.mac || modeOf(x.mac) === 'split').length; // (one without a MAC is always on split)
  const splitGapped = preview?.assignments.filter((x) => !x.own && x.gapped).length ?? 0;
  const planRows: PlanRow[] = [
    { key: '', label: 'Split', chans, warn: !onSplit && chans.length > 0,
      sub: onSplit ? `shared by ${onSplit} adapter${onSplit > 1 ? 's' : ''}${splitGapped ? ` (${splitGapped} gapped)` : ''}` : 'no adapter on split' },
    ...ownChans.map(([m, c]): PlanRow => {
      const s = byMac(m), a = s && preview?.assignments.find((x) => x.own && x.stream === s.stream), b = bandOfChans(c);
      const twin = a && preview?.assignments.find((x) => x !== a && x.own && x.centres.join() === a.centres.join());
      const twinName = twin && stations.find((x) => x.stream === twin.stream)?.label.split(' · ').pop(); // (the short name: …8a:be)
      const sub = !c.length ? 'pick its channels'
        : !s?.open ? 'not in the fleet now'
        : !preview ? 'planning…'
        : !a ? (b && !s.bands.includes(b) ? `cannot hear these: it receives ${s.bands.join(' and ')} GHz only` : 'cannot take these channels')
        : `${steps(a.centres.length)}${a.gapped ? ` · ${gappedText(s, a)}` : ''}${twinName ? ` · same steps as ${twinName}` : ''}`;
      return { key: m, label: s?.label ?? m, colour: s && colourOf(s), chans: c, sub, warn: !c.length || !s?.open || (!!preview && !a) };
    }),
  ];
  const under = (ch: number) => {
    const a = preview?.assignments.find((x) => !x.own && centre(ch) >= x.lo && centre(ch) <= x.hi), s = a && stations.find((x) => x.stream === a.stream);
    return s && colourOf(s);
  };
  const setChansOf = (key: string, c: number[]) => p.setPlan(key ? { who: { ...who, [key]: c } } : { chans: c });
  // the view fits the plan when it starts or its channels change: the split's and the own adapters' (the
  // range buttons then only change what is shown); when no range holds them all (two bands), the split's
  const fitted = useRef('');
  useEffect(() => {
    const own = Object.values(planEv.adapters ?? {}).flatMap((a) => (a === 'out' ? [] : a.stretches));
    const all = [...(planEv.stretches ?? []), ...own].sort((x, y) => x[0] - y[0]);
    const k = planEv.on ? JSON.stringify(all) : '';
    if (k === fitted.current) return;
    fitted.current = k;
    const r = planEv.on ? fitRange(all) ?? fitRange(planEv.stretches?.length ? planEv.stretches : own) : undefined;
    if (r && r !== p.range) p.setRange(r);
  }, [planEv]); // eslint-disable-line react-hooks/exhaustive-deps
  // the keys App routes here (it knows when a focused control keeps them): Space starts or stops the
  // plan, Esc closes its settings
  useEffect(() => {
    p.setKeys({
      space: planToggle,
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
    const pair = pairOf(shown(), diff);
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

  // this PC's adapters not in the fleet (views A and B are closed while it shows)
  const inFleet = new Set([...fleet.map((x) => x.key), ...opening.current.values()]);
  const free = p.devices.filter((d) => d.can_open && !inFleet.has(devKey(d)));

  const list = shown();
  // joined nodes that lend no adapter (after a few seconds: it opens them as it joins)
  const idle = (pairing?.nodes ?? [])
    .map((n) => ({ ...n, seen: st.current.nodes.get(n.id) }))
    .filter((n) => n.up && n.seen?.up && Date.now() - n.seen.since > 5000 && !list.some((s) => s.node === n.id && !s.detached));
  return (
    <main className="smap fleet" aria-label="Fleet">
      <header className="vhead maphead">
        <span className="mtitle">Fleet</span>
        <span className="muted chlabel">{RANGES[p.range].title.replace(/^Channels [^:]*: /, '')}</span>
        <span className="spacer" />
        <div className="seg" role="group" aria-label="Range">
          {(['2.4', '5', 'u12', 'u2e', 'u3'] as Range[]).map((r) => (
            <button key={r} className={r === p.range ? 'on' : ''} aria-pressed={r === p.range} onClick={() => p.setRange(r)} title={RANGES[r].title}>
              {RANGES[r].label}
            </button>
          ))}
        </div>
        <div className="seg" role="group" aria-label="Age window">
          {AGES.map(([a, l]) => (
            <button key={a} className={a === age ? 'on' : ''} aria-pressed={a === age} onClick={() => setAge(a)} title={`Show what was heard within ${l}`}>
              {l}
            </button>
          ))}
        </div>
        <span className="muted ctl-lbl">Lines</span>
        <button className={p.showAvg ? 'on' : ''} aria-pressed={p.showAvg} onClick={() => p.toggleTrace('avg')} title="The average per MHz, smoothed (Smoothing), in the colour of the adapter that gave it">
          average
        </button>
        <button className={p.showPeak ? 'on' : ''} aria-pressed={p.showPeak} onClick={() => p.toggleTrace('peak')} title={`The floating peak per MHz: held, sinking ${PEAK_DB_S} dB/s while heard, as the Single view's peak trace`}>
          peak
        </button>
        <button className={layers ? 'on' : ''} aria-pressed={layers} onClick={() => setLayers(!layers)} title="Each adapter's own line under the merged one">
          Layers
        </button>
        <button className={planEv.on ? 'on' : ''} aria-pressed={planEv.on} onClick={planToggle}
          title="Share the plan's channels between the fleet's adapters (this PC's added ones and the nodes'), sweeping on one grid, with the last settings (Space); it plans again when an adapter comes or goes, and stops when you leave Fleet">
          {planEv.on ? '■ Stop plan' : '▶ Plan'}
        </button>
        <button className={drawer ? 'on' : ''} aria-expanded={drawer} onClick={() => setDrawer(!drawer)} title="The plan's channels, step time and what it gives">
          Plan {drawer ? '▴' : '▾'}
        </button>
        {planEv.on && (changed && !drawer ? (
          <button className="amber" onClick={() => setDrawer(true)} title="The plan's settings differ from the running plan: open them to apply or revert">
            changed · apply…
          </button>
        ) : (
          <span className="muted" title={`Plan version ${planEv.version}: each adapter sweeps its share; each MHz of it is revisited every ${(planEv.revisit_s ?? 0).toFixed(1)} s`}>
            v{planEv.version} · {(planEv.revisit_s ?? 0).toFixed(1)} s
          </span>
        ))}
      </header>
      {note && (
        <div className="strip" role="status">
          <span className="fleet-note">{note}</span>
          <button className="x" onClick={() => setNote(null)} title="Dismiss" aria-label="Dismiss the note">×</button>
        </div>
      )}
      {drawer && (
        <PlanDrawer rows={planRows} sel={Array.isArray(who[planRow]) ? planRow : ''} setSel={setPlanRow} setChans={setChansOf}
          drop={(m) => setMode(m, 'split')} add={(m) => setMode(m, 'own')} splitN={onSplit}
          adds={fleet.filter((x) => x.mac && modeOf(x.mac) === 'split').map((x) => ({ key: x.mac, label: x.label, colour: colourOf(x) }))}
          under={under} period={p.period} setPeriod={p.setPeriod}
          why={planWhy} preview={preview} fleet={fleet.length} running={planEv.on ? planEv : null} changed={changed}
          start={planStart} stop={() => void planCmd({ stop: true })} revert={planRevert} close={() => setDrawer(false)} />
      )}
      <div className="smap-plots band-plots">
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
              </>
            )}
          </div>
        )}
        <table className="band-stations">
          <thead>
            <tr>
              <th />
              <th>Adapter</th>
              <th title="split: it takes a share of the split's channels · own: it sweeps channels of its own · out: left out (kept by its MAC)">In plan</th>
              <th>Plan share</th>
              <th>Last row</th>
              <th title="Difference lane: A minus B, where both heard within the window">A / B</th>
              <th />
            </tr>
          </thead>
          <tbody>
            {list.map((s) => {
              const mode = s.mac ? modeOf(s.mac) : null;
              return (
              <tr key={s.stream}>
                <td>
                  <span className="swatch" style={{ background: colourOf(s) }} />
                </td>
                <td>
                  {s.label} <small className="muted">{s.detail}</small>
                </td>
                <td>
                  {s.mac ? (
                    <div className="seg" role="group" aria-label={`${s.label} in the plan`}>
                      {(['split', 'own', 'out'] as const).map((m) => (
                        <button key={m} className={mode === m ? 'on' : ''} aria-pressed={mode === m}
                          onClick={() => (m === 'own' && mode === 'own' ? (setPlanRow(s.mac), setDrawer(true)) : mode !== m && setMode(s.mac, m))}
                          title={`${MODE_TITLE[m]}${planEv.on ? ' (takes effect when you apply)' : ''}`}>
                          {m}
                        </button>
                      ))}
                    </div>
                  ) : (
                    '—'
                  )}
                </td>
                <td className="share">
                  {(() => {
                    const a = shareOf(s);
                    if (!a)
                      return mode === 'split' && band && !s.bands.includes(band)
                        ? <span className="muted" title={`Its front end receives ${s.bands.join(' and ')} GHz only: give it channels of its own`}>no {band} GHz</span> : '—';
                    const what = a.own ? `own · ch ${chanRuns(Array.isArray(evWho[s.mac]) ? (evWho[s.mac] as number[]) : [])}` : `${mhz(a.lo, 0)}–${mhz(a.hi, 0)} MHz`;
                    const text = `${what} · ${a.centres.length} step${a.centres.length > 1 ? 's' : ''} of ${a.fs / 1e6} MHz`;
                    return a.gapped ? <span title={GAPPED_TITLE}>{text} · {gappedText(s, a)}</span> : text;
                  })()}
                </td>
                <td>{s.last ? `${Math.round((Date.now() - s.last) / 1000)} s ago` : '—'}</td>
                <td>
                  {[0, 1].map((i) => (
                    <button key={i} className={diff[i] === s.stream ? 'on' : ''} aria-pressed={diff[i] === s.stream}
                      onClick={() => setDiff((d) => (i === 0 ? [d[0] === s.stream ? null : s.stream, d[1]] : [d[0], d[1] === s.stream ? null : s.stream]))}>
                      {'AB'[i]}
                    </button>
                  ))}
                </td>
                <td>
                  {s.key && s.open && (
                    <button onClick={() => remove(s)} title="Close it and take it out of the fleet (it is free for the views again)">
                      Remove
                    </button>
                  )}
                  {s.node && paired?.has(s.node) && <ForgetButton id={s.node} name={s.label.split(' · ')[0]} label="Forget node" ask={ask} />}
                </td>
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
                  <td colSpan={4} className="muted">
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
            {!list.length && !idle.length && (
              <tr>
                <td colSpan={7} className="muted">
                  No adapters in the fleet yet: add one of this PC's below, or add a node.
                </td>
              </tr>
            )}
            <tr className="fleet-add">
              <td />
              <td colSpan={6}>
                {free.length ? (
                  <>
                    <span className="muted">Add this PC's: </span>
                    {free.map((d) => (
                      <button key={devKey(d)} onClick={() => add(d)} title="Open it for the fleet (views A and B cannot use it while it is in)">
                        + {devLabel(d)}
                      </button>
                    ))}
                  </>
                ) : (
                  <span className="muted">No free adapter on this PC</span>
                )}{' '}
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
