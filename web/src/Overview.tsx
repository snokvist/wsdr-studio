// SPDX-License-Identifier: GPL-2.0-only
// The overview (http://127.0.0.1:PORT/overview): a page that only shows what runs, for a second screen or a
// wall. The app runs the radios; this page watches on a socket that cannot change anything (server.h
// /ws/view). It shows every adapter that streams (the fleet's, a sweep's, a view's), as the Fleet view's
// model has it (fleetdata.ts):
//   spectrum   each adapter's line in its colour, the max (the merged floating peak) in grey
//   lanes      all of them merged, each adapter (faded by age), where two overlap their difference; max or
//              mean (the floating peak or the average), as the Fleet view's lanes
//   waterfall  the last 5 min, newest on top: each row the strongest heard in it (max or mean, as the
//              lanes); an adapter's value holds until it comes back (a sweep's pass, a node's pause:
//              5 s at least), so a row is whole
// over an axis of only what runs (ovaxis.ts). Each area can move up or down and the dividers resize
// them (the tools show while the pointer is over an area); the layout stays on this PC. After 3 s
// without a move the pointer and the tools hide. Double-click or F: full screen. The screen stays awake
// while something runs. While ELRS is looked for, the links heard show beside the waterfall (its ELRS button hides them).
import { useEffect, useLayoutEffect, useRef, useState, type KeyboardEvent, type MouseEvent, type PointerEvent, type ReactNode } from 'react';
import { RANGES } from './bands';
import { bandOfChan, centre, chName } from './channels';
import { diffPx, fadePx, heatPx } from './colormap';
import { COLOURS, EDGE, fitScale, ingestRow, levelsCompare, newPass, newStation, stationEvent, trackPass, weakest, type Fit, type Pass, type Station } from './fleetdata';
import { Client } from './protocol';
import { Hub, VIEWS } from './hub';
import { ElrsStore, type ElrsLink } from './look/elrs';
import { Sticks } from './look/ElrsPanel';
import { BANDS, WIDE, coverage, gridFor, makeAxis, regrid, sameRanges, type Axis } from './ovaxis';
import { gappedPct } from './util';

const FINE = 800; // a narrow view's cells: at most this many, and one a canvas pixel
const SLACK_MHZ = 0.1; // a row over the grid's end by less than this is within it
const SMOOTH = 0.7; // the average's smoothing (the app's default)
const WIN_S = 300; // the waterfall's time
const HEARD_MS = 60_000; // lines and lanes: what was heard within this; the lanes fade over it
const PAIR_MS = 10_000; // two adapters compared (shading, difference, readout) only where both heard within this
const HOLD_MS = 5000; // the waterfall holds an adapter's newest value at least this long (a sweep: longer)
const IDLE_MS = 3000; // the pointer and the tools hide after this without a move
const ELRS_GONE = 10; // s: a lost link shows this long
const STALL_MS = 3000; // an adapter open and no row for this long: "no data for N s"
const BUSY_TAU_MS = 60_000; // a channel's busy share: over about this long
const BUSY_DB = 6; // busy: this far over the adapter's floor (its quietest fifth within FLOOR_MHZ each side)
const FLOOR_MHZ = 120; // (the noise itself runs up to 9 dB over one floor for all of 6 GHz, 5.5 over this one)
const CH5 = [...RANGES['5'].groups, ...RANGES['6'].groups].filter((g) => !g.out).flatMap((g) => g.chans); // 5 and 6 GHz Wi-Fi channels (68-96 are none)
const CH24_ALL = RANGES['2.4'].groups[0].chans;
const CH24 = [1, 6, 11]; // (2.4 GHz channels overlap: the three that do not)
const mhzOf = (c: number) => centre(c) / 1e6;
const GAP = 0xff130e0b, NONE = 0xff1c1712, EMPTY = 0xff1c1510; // a break, a lane cell not heard, a waterfall cell not heard

type AreaId = 'spec' | 'lanes' | 'wf';
type Layout = { order: AreaId[]; spec: number; lane: number; elrs: boolean }; // sizes in em; the waterfall takes the rest. elrs: the links show
const LAYOUT: Layout = { order: ['spec', 'lanes', 'wf'], spec: 18, lane: 1.5, elrs: true };
const SIZE = { spec: [5, 60], lane: [0.8, 4] } as const;
const STORE = 'wsdr-overview-layout';
const NAME: Record<AreaId, string> = { spec: 'spectrum', lanes: 'lanes', wf: 'waterfall' };

const clamp = (v: number, a: number, b: number) => Math.min(b, Math.max(a, v));
const minus = (v: number) => (v < 0 ? `−${-v}` : `${v}`);
const hhmmss = (t: number) => new Date(t).toTimeString().slice(0, 8);
const lanesParam = () => (new URLSearchParams(location.search).get('lanes') === 'mean' ? 'mean' : 'max');
function loadLayout(): Layout {
  try {
    const l = JSON.parse(localStorage.getItem(STORE) ?? 'null');
    if (l && Array.isArray(l.order) && l.order.length === 3 && LAYOUT.order.every((k) => l.order.includes(k)))
      return { order: l.order, spec: clamp(+l.spec || LAYOUT.spec, ...SIZE.spec), lane: clamp(+l.lane || LAYOUT.lane, ...SIZE.lane), elrs: l.elrs !== false };
  } catch {
    /* (no storage, or not ours: the default) */
  }
  return LAYOUT;
}
// a canvas' backing store to its CSS size times the pixel ratio; true if it changed
function fit(c: HTMLCanvasElement, d: number) {
  const w = Math.max(1, Math.round(c.clientWidth * d)), h = Math.max(1, Math.round(c.clientHeight * d));
  if (c.width === w && c.height === h) return false;
  [c.width, c.height] = [w, h];
  return true;
}

// what is kept per cell of the grid
const perCell = (n: number) => ({
  // the waterfall row being gathered (cells 0..n the mean, n..2n the max)
  acc: new Float32Array(2 * n).fill(NaN) as Float32Array,
  busy: new Float32Array(n) as Float32Array, busyAt: new Float64Array(n) as Float64Array, // the busy share and when it was last counted
  // this frame's: how many adapters heard it within PAIR_MS (the first two of them: compared), the merged
  // peak (within HEARD_MS)
  cnt: new Uint8Array(n), a: new Int16Array(n), b: new Int16Array(n), peak: new Float32Array(n), cellCol: new Uint32Array(n),
});

type Lane = { kind: 'all' } | { kind: 'ad'; s: Station } | { kind: 'diff' };

// The ELRS links heard, beside the waterfall: as many as fit
function Links({ elrs }: { elrs: ElrsStore }) {
  const [links, setLinks] = useState<ElrsLink[]>([]);
  useEffect(() => {
    const id = setInterval(() => setLinks(elrs.links(performance.now())), 250);
    return () => clearInterval(id);
  }, [elrs]);
  return (
    <div className="ov-links">
      {links.filter((l) => l.quiet < ELRS_GONE).map((l) => {
        const state = l.lost ? 'lost' : l.arm === null ? '' : l.arm ? 'armed' : 'disarmed';
        return (
          <div key={l.id} role="group" aria-label="ELRS link" className={`ov-link ${state}`}>
            {l.sticks && <div><Sticks elrs={elrs} id={l.id} /></div>}
            <p><span><b>{l.txDb === null ? '–' : minus(Math.round(l.txDb))}</b> dB</span><span><b>{l.seen}</b> %</span></p>
            {l.tlm.battery && <p className={l.telemetry || l.lost ? '' : 'ov-old'}><span><b>{l.tlm.battery.volts.toFixed(1)}</b> V</span></p>}
            <p className="ov-arm">{state}</p>
          </div>
        );
      })}
    </div>
  );
}

export function Overview() {
  const [elrs] = useState(() => new ElrsStore());
  const st = useRef({
    stations: new Map<number, Station>(),
    colours: new Map<number, string>(), // stream -> its colour (stable: as the Fleet view's)
    planOn: false, plan: [] as [number, number][], // the plan's stretches (MHz)
    grid: WIDE, ...perCell(WIDE.n), // (setAxis changes them)
    rows: [] as Float32Array[], lastRow: 0, // the waterfall's rows (as acc), newest first, one a CSS px; since when acc gathers
    pass: new Map<number, Pass>(), // stream -> its sweep's pass and how long one takes
    fit: null as Fit | null,
    lanes: [] as Lane[], apart: '', // the lane rows and the difference's mean (once a second)
    laneImg: null as ImageData | null, rowImg: null as ImageData | null,
    up: false, lost: 0, fatal: '', reloads: false, // the socket; when it went down; why it gave up (the app was updated); a reload is due
    raf: 0, drawn: 0, mean: false,
  });
  const [lanesMode, setLanesMode] = useState<'max' | 'mean'>(lanesParam);
  const [layout, setLayoutState] = useState<Layout>(loadLayout);
  const [ax, setAx] = useState(() => makeAxis([]));
  const [hover, setHover] = useState<number | null>(null);
  const [idle, setIdle] = useState(false);
  const [, setTick] = useState(0);
  const [geo, setGeo] = useState({ w: 1200, off: 0, mainW: 1400, em: 14 }); // the plot's width and offset in main, the text size
  const spRef = useRef<HTMLCanvasElement>(null), lnRef = useRef<HTMLCanvasElement>(null), wfRef = useRef<HTMLCanvasElement>(null);
  const mainRef = useRef<HTMLElement>(null);
  const drag = useRef<{ j: number; y: number; base: Layout; now: Layout } | null>(null); // now: the layout dragged to
  const moved = useRef(Date.now());
  const axis = useRef<Axis>(ax); // (setAxis changes both: the next row or frame may come before React draws)
  st.current.mean = lanesMode === 'mean';

  const station = (stream: number) => {
    const m = st.current.stations;
    let s = m.get(stream);
    if (!s) m.set(stream, (s = newStation(stream, st.current.grid.n)));
    return s;
  };
  const kOf = (f: number) => Math.floor((f - st.current.grid.lo) / st.current.grid.cell); // the cell of f (MHz)
  // the axis' ranges: what was heard moves to the cells of their grid. df: the bins of a row not taken in yet (Hz)
  const setAxis = (ranges: [number, number][], df = 0) => {
    const t = st.current, from = t.grid, bin = Math.max(df, ...shown(Date.now()).map((s) => s.df)) / 1e6;
    const to = gridFor(ranges, bin, Math.min(FINE, wfRef.current?.width ?? FINE));
    const moves = to.lo !== from.lo || to.n !== from.n || to.cell !== from.cell;
    if (!moves && sameRanges(axis.current.ranges, ranges)) return;
    if (moves) {
      const nan = (v: Float32Array) => regrid(v, from, to, new Float32Array(to.n).fill(NaN) as Float32Array, true);
      const row = (v: Float32Array) => {
        const out = new Float32Array(2 * to.n).fill(NaN) as Float32Array;
        regrid(v.subarray(0, from.n), from, to, out.subarray(0, to.n), true);
        regrid(v.subarray(from.n), from, to, out.subarray(to.n), true);
        return out;
      };
      for (const s of t.stations.values()) {
        [s.val, s.prev, s.pk] = [nan(s.val), nan(s.prev), nan(s.pk)];
        s.at = regrid(s.at, from, to, new Float64Array(to.n));
      }
      const { acc, busy, busyAt } = t;
      Object.assign(t, perCell(to.n), { grid: to, acc: row(acc), rows: t.rows.map(row) });
      regrid(busy, from, to, t.busy);
      regrid(busyAt, from, to, t.busyAt);
    }
    setAx((axis.current = makeAxis(ranges, to.cell)));
  };
  // the adapters shown: those heard within HEARD_MS, by stream
  const shown = (now: number) => [...st.current.stations.values()].filter((s) => now - s.last < HEARD_MS).sort((a, b) => a.stream - b.stream);
  const revisit = (s: Station) => st.current.pass.get(s.stream)?.revisit ?? 0;
  const sweeps = (s: Station, now: number) => s.sweeping || (revisit(s) > 0 && now - s.last < HOLD_MS);
  const colourOf = (s: Station) => st.current.colours.get(s.stream) ?? COLOURS[0];

  // this frame's per-MHz facts over the axis (into the reused arrays in st)
  function cellPass(list: Station[], now: number) {
    const t = st.current;
    for (const f of axis.current.cells) {
      const k = kOf(f);
      let n = 0, pk = NaN;
      for (let i = 0; i < list.length; i++) {
        const s = list[i];
        if (now - s.at[k] >= HEARD_MS || !Number.isFinite(s.val[k])) continue;
        if (!(s.pk[k] <= pk)) pk = s.pk[k];
        if (now - s.at[k] >= PAIR_MS) continue; // (one gone elsewhere a while ago: its old value is no comparison)
        if (n === 0) t.a[k] = i;
        else if (n === 1) t.b[k] = i;
        n++;
      }
      t.cnt[k] = Math.min(255, n);
      t.peak[k] = pk;
    }
  }

  // the socket: every live row of every stream into its station, and into the waterfall row being gathered
  useEffect(() => {
    const h = new Hub(Client.viewer);
    const off = h.subscribe({
      slot: null,
      any: (r) => {
        const s = station(r.slot), t = st.current;
        if (t.grid !== WIDE) { // (a row outside a narrow grid: what it needs)
          const c = (r.f0 + (r.df * r.bins) / 2) / 1e6, half = (EDGE * r.df * r.bins) / 1e6 - SLACK_MHZ;
          setAxis(coverage([...axis.current.ranges, [c - half, c + half]]), r.df);
        }
        const { grid: { lo, n, cell }, acc } = t, w = ingestRow(s, r, lo * 1e6, n, SMOOTH, cell * 1e6);
        // a sweep's pass: how long one takes (its value holds that long in the waterfall)
        const ps = t.pass.get(r.slot) ?? newPass();
        t.pass.set(r.slot, ps);
        trackPass(ps, r, Date.now());
        if (!w) return;
        // (only the cells this row wrote: a notch or a cell between banks keeps another adapter's value)
        for (let k = w.k0; k <= w.k1; k++) {
          if (s.at[k] !== s.lastWhen || !Number.isFinite(s.val[k])) continue;
          if (!(s.val[k] <= acc[k])) acc[k] = s.val[k];
          if (!(s.pk[k] <= acc[n + k])) acc[n + k] = s.pk[k];
        }
        requestDraw();
      },
      // (only a protocol change gives up here: the app was updated; the new page speaks it. Reloaded at
      // most once a minute, so a page the backend cannot match says so instead of reloading forever)
      giveUp: (why) => {
        const t = st.current;
        t.fatal = why;
        h.stop();
        setTick((x) => x + 1);
        const last = Number(sessionStorage.getItem('wsdr-overview-reload') ?? 0);
        if (Date.now() - last > 60_000) {
          t.reloads = true;
          sessionStorage.setItem('wsdr-overview-reload', String(Date.now()));
          setTimeout(() => location.reload(), 3000);
        }
      },
      connection: (up) => {
        const t = st.current;
        t.up = up;
        if (!up) {
          t.lost = Date.now();
          // (the app may come back without some: each open one says so again, in its caps)
          for (const s of t.stations.values()) s.open = false;
          t.pass.clear();
          elrs.clear();
        }
        // (each time the socket comes up: the hub's nodes send rows while someone watches)
        if (up) void h.request('fleet', { watch: true }).catch(() => {});
        setTick((x) => x + 1);
      },
      event: (e) => {
        const t = st.current;
        if (e.type === 'plan') {
          t.planOn = !!e.on;
          t.plan = e.on && Array.isArray(e.assignments) ? e.assignments.map((a: { lo: number; hi: number }) => [a.lo / 1e6, a.hi / 1e6]) : [];
          return;
        }
        if (e.type === 'elrs') return elrs.add(e.slot, e, performance.now());
        if (typeof e.slot === 'number') stationEvent(station(e.slot), e);
      },
    });
    h.start();
    return () => {
      off();
      h.stop();
    };
  }, []); // eslint-disable-line react-hooks/exhaustive-deps

  // once a second: the axis, the colours, the scale, the lane rows, the busy shares, the text
  useEffect(() => {
    const id = setInterval(() => {
      const t = st.current, now = Date.now(), list = shown(now), { lo, n, cell } = t.grid;
      // the axis: what was heard within the waterfall's time, and the plan
      const spans: [number, number][] = [...t.plan];
      for (const s of t.stations.values()) {
        if (now - s.last > WIN_S * 1000) continue;
        for (const [ba, bb] of BANDS) { // (per band: one heard in two does not stretch either to its edge)
          let a = -1, b = -1;
          for (let k = Math.max(0, kOf(ba)); k < Math.min(n, kOf(bb)); k++)
            if (now - s.at[k] < WIN_S * 1000) {
              if (a < 0) a = k;
              b = k;
            }
          if (a >= 0) spans.push([lo + a * cell, lo + (b + 1) * cell]);
        }
      }
      setAxis(coverage(spans));
      const { cells } = axis.current;
      // colours by place, as the Fleet view's: its adapters (open, or heard), then the views'
      [...t.stations.values()]
        .filter((s) => s.open || s.last > 0)
        .sort((a, b) => Number(a.stream < VIEWS) - Number(b.stream < VIEWS) || a.stream - b.stream)
        .forEach((s, i) => t.colours.set(s.stream, COLOURS[i % COLOURS.length]));
      // the scale (fitScale), the lane rows and the difference's mean
      cellPass(list, now);
      const vals: number[] = [];
      let top = -Infinity, overlap = false, sum = 0, cnt = 0;
      for (const f of cells) {
        const k = kOf(f), v = weakest(list, k, now, HEARD_MS);
        if (Number.isFinite(v)) vals.push(v);
        if (Number.isFinite(t.peak[k])) top = Math.max(top, t.peak[k]);
        if (t.cnt[k] > 1) {
          overlap = true;
          const a = list[t.a[k]], b = list[t.b[k]];
          if (!levelsCompare(a, b)) continue;
          sum += a.val[k] - b.val[k];
          cnt++;
        }
      }
      const was = t.fit;
      t.fit = fitScale(vals.sort((a, b) => a - b), top, t.fit, now);
      if (was && (was.dbMin !== t.fit.dbMin || was.dbMax !== t.fit.dbMax)) paintWaterfall(true);
      t.lanes = [...(list.length > 1 ? [{ kind: 'all' } as Lane] : []), ...list.map((s) => ({ kind: 'ad', s }) as Lane), ...(overlap ? [{ kind: 'diff' } as Lane] : [])];
      t.apart = cnt ? `${Math.abs(sum / cnt).toFixed(1)} dB apart` : overlap ? 'not comparable' : '';
      // the busy shares: each MHz heard since it was last counted, busy if an adapter that heard it there
      // heard it BUSY_DB over its own floor (adapters' floors differ: gain, calibration, a gapped capture)
      // (per band too: 2.4 GHz is far louder than 5 GHz, one floor over both made all of 2.4 GHz busy; a floor
      // each 10 MHz)
      const band = (f: number) => BANDS.findIndex(([a, b]) => f >= a && f < b);
      const floorAt = (s: Station, c: number) => {
        const own: number[] = [];
        for (const f of cells) {
          const k = kOf(f);
          if (Math.abs(f - c) < FLOOR_MHZ && band(f) === band(c) && now - s.at[k] < HEARD_MS && Number.isFinite(s.val[k])) own.push(s.val[k]);
        }
        return own.length > 10 ? own.sort((x, y) => x - y)[Math.floor(own.length * 0.2)] : NaN;
      };
      let at = NaN, floors: number[] = [];
      for (const f of cells) {
        const k = kOf(f), c = Math.floor(f / 10) * 10 + 5;
        if (c !== at) [at, floors] = [c, list.map((s) => floorAt(s, c))];
        let heard = false, ind = 0;
        list.forEach((s, i) => {
          const fl = floors[i];
          if (!Number.isFinite(fl) || now - s.at[k] >= 1000 || !Number.isFinite(s.val[k])) return;
          heard = true;
          if (s.val[k] > fl + BUSY_DB) ind = 1;
        });
        if (!heard) continue;
        const dt = t.busyAt[k] ? now - t.busyAt[k] : Infinity;
        t.busy[k] += (1 - Math.exp(-dt / BUSY_TAU_MS)) * (ind - t.busy[k]);
        t.busyAt[k] = now;
      }
      setTick((x) => x + 1);
    }, 1000);
    return () => clearInterval(id);
  }, []); // eslint-disable-line react-hooks/exhaustive-deps

  // the waterfall: a row each WIN_S / its height, scrolled in (the row a trim drops is the next one's buffer)
  useEffect(() => {
    const id = setInterval(() => {
      const t = st.current, c = wfRef.current, now = Date.now();
      if (!c) return;
      const { n } = t.grid, H = Math.max(1, c.clientHeight), rowMs = (WIN_S * 1000) / H;
      if (!t.lastRow) t.lastRow = now;
      let added = 0;
      while (now - t.lastRow >= rowMs && added < H) {
        // the cells an adapter did not come to in this row: its newest value, while that is within two
        // of its passes and a row, and at least HOLD_MS (a sweep's row is whole, as the Sweep view's row a
        // pass, and a node's link pausing a few seconds leaves no stripes; a stopped sweep's go after 30 s).
        // Every row added (a late tick adds two)
        for (const s of shown(now)) {
          const hold = Math.min(30_000, Math.max(HOLD_MS, 2 * revisit(s) + rowMs));
          for (const f of axis.current.cells) {
            const k = kOf(f);
            if (!Number.isNaN(t.acc[k]) || now - s.at[k] >= hold || !Number.isFinite(s.val[k])) continue;
            if (!(s.val[k] <= t.acc[k])) t.acc[k] = s.val[k];
            if (!(s.pk[k] <= t.acc[n + k])) t.acc[n + k] = s.pk[k];
          }
        }
        t.rows.unshift(t.acc);
        t.acc = (t.rows.length > H ? t.rows.pop()! : new Float32Array(2 * n)).fill(NaN);
        t.lastRow += rowMs;
        added++;
      }
      if (now - t.lastRow >= rowMs) t.lastRow = now; // (a stall longer than the whole waterfall)
      if (added) paintWaterfall(false, added);
    }, 100);
    return () => clearInterval(id);
  }, []); // eslint-disable-line react-hooks/exhaustive-deps

  // the pointer and the tools hide after IDLE_MS still; F: full screen; the screen stays awake
  useEffect(() => {
    const wake = () => {
      moved.current = Date.now();
      setIdle(false);
    };
    const key = (e: globalThis.KeyboardEvent) => {
      if ((e.key === 'f' || e.key === 'F') && !e.ctrlKey && !e.metaKey && !e.altKey && !(e.target as Element)?.closest?.('.ov-split')) fullscreen();
    };
    const id = setInterval(() => {
      if (!drag.current && Date.now() - moved.current > IDLE_MS) setIdle(true);
    }, 500);
    let lock: WakeLockSentinel | null = null, busy = false; // (one request or release at a time)
    const sync = async () => {
      if (busy) return;
      busy = true;
      const want = document.visibilityState === 'visible' && st.current.up && shown(Date.now()).length > 0;
      try {
        if (want && !lock && 'wakeLock' in navigator) {
          lock = await navigator.wakeLock.request('screen');
          lock.addEventListener('release', () => (lock = null));
        } else if (!want && lock) {
          await lock.release();
          lock = null;
        }
      } catch {
        /* (not allowed here: the screen may sleep) */
      }
      busy = false;
    };
    const lockId = setInterval(sync, 5000);
    document.addEventListener('visibilitychange', sync);
    window.addEventListener('mousemove', wake);
    window.addEventListener('keydown', key);
    return () => {
      clearInterval(id);
      clearInterval(lockId);
      document.removeEventListener('visibilitychange', sync);
      window.removeEventListener('mousemove', wake);
      window.removeEventListener('keydown', key);
      void lock?.release().catch(() => {});
    };
  }, []); // eslint-disable-line react-hooks/exhaustive-deps

  // the plot's width and place, and the text size (for the labels that fit and the readout)
  useLayoutEffect(() => {
    const c = spRef.current, m = mainRef.current;
    if (!c || !m) return;
    const ro = new ResizeObserver(() => {
      setGeo({ w: c.clientWidth, off: c.getBoundingClientRect().left - m.getBoundingClientRect().left, mainW: m.clientWidth, em: parseFloat(getComputedStyle(m).fontSize) || 14 });
      paintWaterfall(false); // (fit() tells whether its size changed)
      requestDraw();
    });
    for (const el of [c, m, wfRef.current!]) ro.observe(el);
    return () => ro.disconnect();
  }, []); // eslint-disable-line react-hooks/exhaustive-deps
  // a new axis or max | mean: the waterfall again from its rows; a new axis, layout or mode: drawn at once
  useEffect(() => paintWaterfall(true), [ax, lanesMode]); // eslint-disable-line react-hooks/exhaustive-deps
  useEffect(() => requestDraw(), [ax, layout, lanesMode]); // eslint-disable-line react-hooks/exhaustive-deps

  function requestDraw() {
    const t = st.current;
    if (t.raf) return;
    // (at most 10 a second: a wall screen need not spend more)
    t.raf = window.setTimeout(() => requestAnimationFrame(() => {
      t.raf = 0;
      t.drawn = performance.now();
      draw();
    }), Math.max(0, 100 - (performance.now() - t.drawn)));
  }

  // each canvas column's MHz cell (-1: a break), per width and axis
  const colCache = useRef<{ w: number; ax: Axis | null; col: Int32Array }>({ w: 0, ax: null, col: new Int32Array(0) });
  function columns(w: number) {
    const cc = colCache.current, a = axis.current;
    if (cc.w !== w || cc.ax !== a) {
      const col = new Int32Array(w);
      for (let x = 0; x < w; x++) {
        const f = a.fAt((x + 0.5) / w);
        col[x] = f == null ? -1 : kOf(f);
      }
      colCache.current = { w, ax: a, col };
    }
    return colCache.current.col;
  }

  // the waterfall's canvas: all rows (a new scale, axis or size: into one image), or `added` new ones scrolled in
  function paintWaterfall(all: boolean, added = 0) {
    const c = wfRef.current;
    if (!c) return;
    // (a whole number of device px a row, rd: at a fractional pixel ratio a scroll and a full repaint
    // then agree, the canvas stretched to its CSS height)
    const t = st.current, d = window.devicePixelRatio || 1, rd = Math.max(1, Math.round(d));
    const H = Math.max(1, c.clientHeight), w = Math.max(1, Math.round(c.clientWidth * d));
    if (c.width !== w || c.height !== H * rd) {
      [c.width, c.height] = [w, H * rd];
      all = true;
    }
    const col = columns(w), lo = t.fit?.dbMin ?? -100, hi = t.fit?.dbMax ?? -40, half = t.mean ? 0 : t.grid.n;
    const g = c.getContext('2d')!;
    // a row's pixels (its mean or its max half) into px from line y0, rh lines
    const put = (row: Float32Array | undefined, px: Uint32Array, y0: number, rh: number) => {
      for (let x = 0; x < w; x++) {
        const k = col[x], v = k < 0 || !row ? NaN : row[half + k];
        px[y0 * w + x] = k < 0 ? GAP : Number.isFinite(v) ? heatPx(v, lo, hi) : EMPTY;
      }
      for (let y = 1; y < rh; y++) px.copyWithin((y0 + y) * w, y0 * w, (y0 + 1) * w);
    };
    if (all) {
      const img = g.createImageData(w, c.height), px = new Uint32Array(img.data.buffer);
      for (let y = 0; y < H; y++) put(t.rows[y], px, y * rd, rd);
      g.putImageData(img, 0, 0);
    } else if (added) {
      const dy = added * rd;
      g.drawImage(c, 0, 0, w, c.height - dy, 0, dy, w, c.height - dy);
      if (!t.rowImg || t.rowImg.width !== w || t.rowImg.height !== rd) t.rowImg = g.createImageData(w, rd);
      const px = new Uint32Array(t.rowImg.data.buffer);
      for (let y = 0; y < added && y < t.rows.length; y++) {
        put(t.rows[y], px, 0, rd);
        g.putImageData(t.rowImg, 0, y * rd);
      }
    }
  }

  function draw() {
    const sp = spRef.current, ln = lnRef.current;
    if (!sp || !ln) return;
    const t = st.current, now = Date.now(), list = shown(now), d = window.devicePixelRatio || 1, a = axis.current;
    const lo = t.fit?.dbMin ?? -100, hi = t.fit?.dbMax ?? -40;
    fit(sp, d);
    fit(ln, d);
    cellPass(list, now);
    const xOf = (f: number) => a.X(f) * sp.width;
    // spectrum: breaks; shaded where two adapters hear the same MHz; the grid; the max; each adapter's line
    const c = sp.getContext('2d')!, H = sp.height, yOf = (v: number) => H * (1 - (clamp(v, lo, hi) - lo) / (hi - lo));
    c.fillStyle = '#0b0e13';
    c.fillRect(0, 0, sp.width, H);
    c.fillStyle = '#10151c';
    for (const p of a.parts) c.fillRect(xOf(p.a), 0, xOf(p.b) - xOf(p.a), H);
    c.fillStyle = 'rgba(169,184,201,0.1)';
    for (let i = 0; i < a.cells.length; ) {
      if (t.cnt[kOf(a.cells[i])] < 2) {
        i++;
        continue;
      }
      let j = i;
      while (j + 1 < a.cells.length && a.cells[j + 1] === a.cells[j] + a.cell && t.cnt[kOf(a.cells[j + 1])] > 1) j++;
      c.fillRect(xOf(a.cells[i]), 0, xOf(a.cells[j] + a.cell) - xOf(a.cells[i]), H);
      i = j + 1;
    }
    c.fillStyle = '#1d2733';
    for (const v of ticks(lo, hi)) c.fillRect(0, Math.round(yOf(v)), sp.width, Math.max(1, Math.round(d)));
    // a line through each cell's centre (a new stroke at a gap or a break)
    const line = (val: (k: number) => number, colour: string, width: number) => {
      c.strokeStyle = colour;
      c.lineWidth = width * d;
      c.beginPath();
      let prev = NaN;
      for (const f of a.cells) {
        const v = val(kOf(f));
        if (!Number.isFinite(v)) {
          prev = NaN;
          continue;
        }
        if (prev === f - a.cell) c.lineTo(xOf(f + a.cell / 2), yOf(v));
        else c.moveTo(xOf(f + a.cell / 2), yOf(v));
        prev = f;
      }
      c.stroke();
    };
    line((k) => t.peak[k], '#8d99a8', 1);
    for (const s of list) line((k) => (now - s.at[k] < HEARD_MS ? s.val[k] : NaN), colourOf(s), 1.5);
    // lanes: per lane a colour per MHz cell, one pixel line of it, copied down; a dark line between lanes
    const rows = t.lanes.filter((r) => r.kind !== 'ad' || list.includes(r.s)), lw = ln.width, lcol = columns(lw);
    if (!t.laneImg || t.laneImg.width !== lw || t.laneImg.height !== ln.height) t.laneImg = ln.getContext('2d')!.createImageData(lw, ln.height);
    const px = new Uint32Array(t.laneImg.data.buffer), lh = ln.height / Math.max(1, rows.length), cell = t.cellCol;
    px.fill(GAP);
    rows.forEach((r, ri) => {
      for (const f of a.cells) {
        const k = kOf(f);
        let p = NONE;
        if (r.kind === 'diff') {
          const a = list[t.a[k]], b = list[t.b[k]]; // (the first two heard there)
          if (t.cnt[k] > 1 && levelsCompare(a, b)) p = diffPx(a.val[k] - b.val[k]);
        } else {
          let v = NaN, age = Infinity;
          for (const s of r.kind === 'all' ? list : [r.s]) {
            const ag = now - s.at[k], x = t.mean ? s.val[k] : s.pk[k];
            if (ag >= HEARD_MS) continue;
            if (!(x <= v)) v = x;
            age = Math.min(age, ag);
          }
          if (Number.isFinite(v)) p = fadePx(heatPx(v, lo, hi), age, HEARD_MS);
        }
        cell[k] = p;
      }
      const y0 = Math.round(ri * lh), y1 = Math.round((ri + 1) * lh) - Math.max(1, Math.round(d));
      if (y1 <= y0) return;
      for (let x = 0; x < lw; x++) px[y0 * lw + x] = lcol[x] < 0 ? GAP : cell[lcol[x]];
      for (let y = y0 + 1; y < y1; y++) px.copyWithin(y * lw, y0 * lw, (y0 + 1) * lw);
    });
    ln.getContext('2d')!.putImageData(t.laneImg, 0, 0);
  }

  // ---- the layout: kept on this PC
  const setLayout = (l: Layout) => {
    setLayoutState(l);
    try {
      localStorage.setItem(STORE, JSON.stringify(l));
    } catch {
      /* (no storage: for this visit only) */
    }
  };
  const moveArea = (id: AreaId, dir: -1 | 1) => {
    const o = [...layout.order], i = o.indexOf(id), j = i + dir;
    if (j < 0 || j >= o.length) return;
    [o[i], o[j]] = [o[j], o[i]];
    setLayout({ ...layout, order: o });
  };
  // the divider between places j and j+1 sizes the area above it, or below it when the waterfall (which
  // takes the rest) is above: each divider its own area
  const resized = (j: number, dy: number, base: Layout, nLanes: number): Layout => {
    const below = base.order.indexOf('wf') <= j, target = base.order[below ? j + 1 : j], sign = below ? -1 : 1;
    if (target === 'spec') return { ...base, spec: clamp(base.spec + (sign * dy) / geo.em, ...SIZE.spec) };
    if (target === 'lanes') return { ...base, lane: clamp(base.lane + (sign * dy) / geo.em / Math.max(1, nLanes), ...SIZE.lane) };
    return base;
  };
  const pickLanes = (v: 'max' | 'mean') => {
    setLanesMode(v);
    const u = new URL(location.href);
    u.searchParams.set('lanes', v);
    history.replaceState(null, '', u); // (a reload or a bookmark keeps it)
  };

  // ---- what the text says (once a second, and on a move)
  const t = st.current, now = Date.now(), list = shown(now), { w: plotW, em } = geo;
  // (a node's adapters all carry its name: where two shown do, each goes by its MAC's end, as this PC's)
  const nameOf = (s: Station) => (s.mac && list.some((o) => o !== s && o.name === s.name) ? `…${s.mac.slice(-5)}` : s.name);
  const rows = t.lanes.filter((r) => r.kind !== 'ad' || list.includes(r.s)), laneH = layout.lane * em;
  const lastRow = Math.max(0, ...[...t.stations.values()].map((s) => s.last));
  const live = t.up && !t.fatal && (list.length > 0 || [...t.stations.values()].some((s) => s.open));
  const stalled = live && now - lastRow > STALL_MS;
  const status = t.fatal ? 'Updated' : !t.up ? 'No connection' : !live ? 'Not running'
    : `${t.planOn ? 'Fleet' : list.some((s) => sweeps(s, now)) ? 'Sweep' : 'Live'} · ${list.length} adapter${list.length === 1 ? '' : 's'}`;
  const age = !t.up ? (t.lost ? `no data since ${hhmmss(t.lost)}` : '') : stalled ? (lastRow ? `no data for ${Math.round((now - lastRow) / 1000)} s` : 'no data yet') : '';
  const pxPerMHz = plotW * ax.sc;
  const chEm = (pxPerMHz * 20) / em, chs = CH5.filter((c, i) => ax.partOf(mhzOf(c)) && (chEm >= 2.2 || i % (chEm >= 1.1 ? 2 : chEm >= 0.55 ? 4 : 8) === 0));
  const ch24 = (pxPerMHz * 25 >= 2.2 * em ? CH24 : [6]).filter((c) => ax.partOf(mhzOf(c))); // (as the 5 GHz ones: only those on the axis)
  const mStep = [50, 100, 200, 250, 500].find((s) => pxPerMHz * s >= 5.5 * em) ?? 500;
  const mTicks = ax.parts
    .flatMap((p) => (p.b - p.a < mStep ? [p.a] : Array.from({ length: Math.floor(p.b / mStep) - Math.ceil(p.a / mStep) + 1 }, (_, i) => (Math.ceil(p.a / mStep) + i) * mStep)))
    .filter((f) => ax.X(f) <= 1 - (2.5 * em) / Math.max(1, plotW)); // (none under "MHz")
  const pctOf = (s: Station) => (s.gapped ? ` ${gappedPct(s.fs, s.usb3, s.shipUs)} %` : '');
  const laneName = (r: Lane, i: number) =>
    (r.kind === 'all' ? 'all' : r.kind === 'diff' ? t.apart || 'difference' : nameOf(r.s) + pctOf(r.s)) + (i === 0 ? ` · ${lanesMode}` : '');
  const busiest = !list.length ? [] : [...CH24, ...CH5]
    .map((c) => ({ c, f: mhzOf(c) }))
    .filter(({ f }) => ax.partOf(f))
    .map(({ c, f }) => {
      // (only what was heard within HEARD_MS, and most of the channel: one no adapter listens to any more keeps its last share)
      const k0 = Math.max(0, kOf(f - 9)), k1 = Math.min(t.grid.n, kOf(f + 10)), { cell } = t.grid;
      let s = 0, cnt = 0;
      for (let k = k0; k < k1; k++) {
        if (now - t.busyAt[k] >= HEARD_MS) continue;
        s += t.busy[k];
        cnt++;
      }
      return { c, f, p: cnt * cell > 9.5 ? (s * cell) / 19 : 0 };
    })
    .filter((b) => b.p >= 0.05)
    .sort((a, b) => b.p - a.p)
    .slice(0, 3);

  // the readout under the pointer
  let readout: { x: number; head: string; rows: [string, string, string][]; note: string } | null = null;
  if (hover != null && t.up && list.length) {
    const k = kOf(hover), ch = hover < 3000 ? CH24_ALL.find((c) => Math.abs(mhzOf(c) - hover) <= 2) : CH5.find((c) => Math.abs(mhzOf(c) - hover) <= 10);
    const fmt = (v: number) => (Number.isFinite(v) ? `${minus(Math.round(v))} dB` : '–');
    const [a, b] = list.filter((s) => now - s.at[k] < PAIR_MS && Number.isFinite(s.val[k])); // (as the difference lane)
    const g = list.find((s) => s.gapped && now - s.at[k] < HEARD_MS);
    readout = {
      x: geo.off + ax.X(hover + ax.cell / 2) * plotW, // (the cell's centre, as the spectrum's line)
      head: `${+hover.toFixed(2)} MHz${ch ? ` · ch ${chName(ch)}` : ''}`,
      rows: [
        ...list.map((s): [string, string, string] => [nameOf(s), fmt(now - s.at[k] < HEARD_MS ? s.val[k] : NaN), colourOf(s)]),
        ['max', fmt(t.peak[k]), '#8d99a8'],
      ],
      note: [
        !a || !b ? ''
          : !levelsCompare(a, b) ? 'A MediaTek card and another receiver: their levels do not compare.'
          : `${nameOf(a)} reads ${Math.abs(a.val[k] - b.val[k]).toFixed(1)} dB ${a.val[k] < b.val[k] ? 'below' : 'above'} ${nameOf(b)} here.`,
        g ? `${nameOf(g)} hears${pctOf(g)} of the time (gapped).` : '',
      ].filter(Boolean).join(' '),
    };
  }
  const sweepMarks = list.filter((s) => sweeps(s, now) && now - s.last < 1500 && s.spanHi > s.spanLo);

  const onMove = (e: MouseEvent) => {
    const c = spRef.current;
    if (!c || drag.current) return;
    const r = c.getBoundingClientRect(), x = (e.clientX - r.left) / r.width;
    const f = x >= 0 && x <= 1 ? ax.fAt(x) : null;
    if (f !== hover) setHover(f);
  };
  const startDrag = (j: number) => (e: PointerEvent) => {
    if (e.button !== 0) return;
    e.preventDefault();
    e.currentTarget.setPointerCapture(e.pointerId);
    drag.current = { j, y: e.clientY, base: layout, now: layout };
  };
  const dragMove = (e: PointerEvent) => {
    const dr = drag.current;
    if (!dr) return;
    dr.now = resized(dr.j, e.clientY - dr.y, dr.base, rows.length);
    setLayoutState(dr.now);
  };
  const dragEnd = () => {
    const dr = drag.current;
    if (!dr) return;
    drag.current = null;
    setLayout(dr.now);
  };
  const splitKey = (j: number) => (e: KeyboardEvent) => {
    const dir = e.key === 'ArrowUp' ? -1 : e.key === 'ArrowDown' ? 1 : 0;
    if (!dir) return;
    e.preventDefault();
    setLayout(resized(j, dir * em, layout, rows.length));
  };
  const at = (id: AreaId) => layout.order.indexOf(id);
  const tools = (id: AreaId, extra?: ReactNode) => (
    <span className="ov-tools">
      {extra}
      <button aria-label={`Move the ${NAME[id]} up`} disabled={at(id) === 0} onClick={() => moveArea(id, -1)}>↑</button>
      <button aria-label={`Move the ${NAME[id]} down`} disabled={at(id) === 2} onClick={() => moveArea(id, 1)}>↓</button>
    </span>
  );
  const split = (j: number) => (
    <div className="ov-split" role="separator" aria-orientation="horizontal" tabIndex={0} style={{ order: 3 + 2 * j }}
      aria-label={`Resize: between the ${NAME[layout.order[j]]} and the ${NAME[layout.order[j + 1]]} (arrow keys)`}
      onPointerDown={startDrag(j)} onPointerMove={dragMove} onPointerUp={dragEnd} onPointerCancel={dragEnd} onKeyDown={splitKey(j)}>
      <span /><span /><span />
    </div>
  );
  const lo = t.fit?.dbMin ?? -100, hi = t.fit?.dbMax ?? -40;

  return (
    <div className={`ov${idle ? ' idle' : ''}`} onDoubleClick={(e) => !(e.target as Element).closest('button, .ov-split, .ov-tools') && fullscreen()}>
      <header className="ov-head">
        <span className="ov-app">wsdr-studio</span>
        <span role="status" className="ov-status"><span className={`ov-dot ${live ? 'on' : !t.up ? 'lost' : ''}`} aria-hidden="true" />{status}</span>
        <span className="ov-warn">{age}</span>
        <span className="ov-fill" />
        <span className="ov-clock">{new Date().toTimeString().slice(0, 5)}</span>
      </header>
      <main ref={mainRef} className="ov-main" onMouseMove={onMove} onMouseLeave={() => setHover(null)}>
        <div className="ov-stack" style={{ opacity: live ? 1 : 0.35 }}>
          <div className="ov-row ov-chans">
            <span />
            <div>
              {chs.map((c) => <span key={c} style={{ left: `${ax.X(mhzOf(c)) * 100}%` }}>{chName(c)}</span>)}
              {ch24.map((c) => <span key={`2-${c}`} style={{ left: `${ax.X(mhzOf(c)) * 100}%` }}>{c}</span>)}
            </div>
            <span />
          </div>
          <section className="ov-row ov-area" aria-label="Spectrum" style={{ order: 2 + 2 * at('spec'), flex: `0 1 ${layout.spec}em`, minHeight: `${SIZE.spec[0]}em` }}>
            <div className="ov-y">{ticks(lo, hi).map((v) => <span key={v} style={{ top: `${(1 - (v - lo) / (hi - lo)) * 100}%` }}>{minus(v)}</span>)}</div>
            <div className="ov-cell">
              <canvas ref={spRef} role="img" aria-label="Spectrum: each adapter in its colour, the max in grey" />
              {tools('spec')}
            </div>
            <div className="ov-key">{list.length ? 'max' : ''}</div>
          </section>
          {split(0)}
          <section className="ov-row ov-area" aria-label="Lanes" style={{ order: 2 + 2 * at('lanes'), flex: 'none', height: `${Math.max(1, rows.length) * layout.lane}em`, visibility: rows.length ? 'visible' : 'hidden' }}>
            <span />
            <div className="ov-cell">
              <canvas ref={lnRef} role="img" aria-label={`Lanes, ${lanesMode} per MHz: ${rows.map((r) => (r.kind === 'ad' ? nameOf(r.s) : r.kind)).join(', ')}`} />
              {tools('lanes', (
                <span className="ov-seg" role="radiogroup" aria-label="The lanes and the waterfall show">
                  {(['max', 'mean'] as const).map((v) => (
                    <button key={v} role="radio" aria-checked={lanesMode === v} onClick={() => pickLanes(v)}>{v}</button>
                  ))}
                </span>
              ))}
            </div>
            <div className="ov-names">
              {rows.map((r, i) => (
                <span key={r.kind === 'ad' ? r.s.stream : r.kind} title={laneName(r, i)} style={{ top: i * laneH, height: laneH, lineHeight: `${laneH}px`, color: r.kind === 'ad' ? colourOf(r.s) : undefined }}>{laneName(r, i)}</span>
              ))}
            </div>
          </section>
          {split(1)}
          <section className="ov-row ov-area" aria-label="Waterfall" style={{ order: 2 + 2 * at('wf'), flex: '1 1 0', minHeight: '6em' }}>
            <span />
            <div className="ov-cell">
              <canvas ref={wfRef} role="img" aria-label={`Waterfall, newest on top, the last 5 min: the ${lanesMode} heard in each row`} />
              {sweepMarks.map((s) => (
                <span key={s.stream} className="ov-sweep" style={{ left: `${ax.X(s.spanLo / 1e6) * 100}%`, width: `${(ax.X(s.spanHi / 1e6) - ax.X(s.spanLo / 1e6)) * 100}%` }} />
              ))}
              {tools('wf', [...t.stations.values()].some((s) => s.open && s.look === 'elrs') && (
                <button aria-pressed={layout.elrs} onClick={() => setLayout({ ...layout, elrs: !layout.elrs })}>ELRS</button>
              ))}
            </div>
            <div className="ov-t"><span>now</span>{layout.elrs && <Links elrs={elrs} />}<span>−5 min</span></div>
          </section>
          <div className="ov-row ov-mhz">
            <span />
            <div>{mTicks.map((f) => <span key={f} style={{ left: `${ax.X(f) * 100}%` }}>{f}</span>)}</div>
            <span className="ov-unit">MHz</span>
          </div>
        </div>
        {readout && (
          <>
            <div className="ov-cursor" style={{ left: readout.x }} aria-hidden="true" />
            <div className="ov-readout" style={{ left: readout.x, transform: readout.x + 21 * em > geo.mainW ? 'translateX(calc(-100% - 10px))' : 'translateX(10px)' }}>
              <div className="ov-readout-head">{readout.head}</div>
              {readout.rows.map(([l, v, c]) => <div key={l} className="ov-readout-row"><span style={{ color: c }}>{l}</span><span>{v}</span></div>)}
              {readout.note && <div className="ov-readout-note">{readout.note}</div>}
            </div>
          </>
        )}
        {!live && (
          <div className="ov-overlay">
            <div>
              <div className="ov-overlay-head">{t.fatal ? 'wsdr-studio was updated' : !t.up ? 'No connection to wsdr-studio' : 'Nothing is running'}</div>
              <div>{t.fatal ? (t.reloads ? 'This page reloads to match it.' : 'Reload this page to match it.') : !t.up ? 'Is the app open on this PC? This page tries again every few seconds.' : 'Start a sweep or the fleet in the wsdr-studio app. This page follows it by itself.'}</div>
            </div>
          </div>
        )}
      </main>
      <footer className="ov-foot">
        {busiest.map((b) => <span key={b.f}>{bandOfChan(b.c) === '5' ? '' : `${bandOfChan(b.c)} GHz `}ch {chName(b.c)} <span className="ov-dim">{Math.round(b.p * 100)} % busy</span></span>)}
      </footer>
    </div>
  );
}

// three level marks over the scale, on whole 10 dB (deliberately few: the page is read from across a
// room; util.ts' dbStep packs labels by pixel height for the app's plots)
function ticks(lo: number, hi: number) {
  const step = Math.max(10, Math.ceil((hi - lo) / 3 / 10) * 10), out: number[] = [];
  for (let v = Math.ceil((lo + 2) / step) * step; v <= hi - 2; v += step) out.push(v);
  return out;
}

function fullscreen() {
  const p = document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen();
  void p?.catch(() => {});
}
