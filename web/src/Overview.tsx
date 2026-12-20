// SPDX-License-Identifier: GPL-2.0-only
// The overview (http://127.0.0.1:PORT/overview): a page that only shows what runs, for a second screen or a
// wall. The app runs the radios; this page watches on a socket that cannot change anything (server.h
// /ws/view). It shows every adapter that is open (the fleet's, a sweep's, a view's), as the Fleet view's
// model has it (fleetdata.ts):
//   spectrum   each adapter's line in its colour, the max (the merged floating peak) in grey
//   waterfall  the last 5 min, newest on top: each row the strongest heard in it (max or mean, as the
//              lanes); an adapter's value holds until it comes back (a sweep's pass, a node's pause:
//              5 s at least), so a row is whole
//   lanes      all of them merged, where two overlap their difference, each adapter (faded by age); max or
//              mean (the floating peak or the average), as the Fleet view's lanes
//   links      the ELRS links heard, while ELRS is looked for
// Everything has one place and size, from the window's size alone (ovlayout.ts); the scale is fixed, so a colour
// always means the same level. The axis (ovaxis.ts) covers what the adapters are tuned to; its two bands can be
// hidden (kept on this PC, as max | mean). After 3 s without a move the pointer hides. Double-click or F: full
// screen. The screen stays awake while something runs.
import { Fragment, useEffect, useLayoutEffect, useRef, useState, type CSSProperties, type MouseEvent } from 'react';
import { RANGES } from './bands';
import { bandOfChan, centre, chName } from './channels';
import { diffPx, fadePx, heatPx } from './colormap';
import { COLOURS, EDGE, ingestRow, levelsCompare, newPass, newStation, stationEvent, trackPass, type Pass, type Station } from './fleetdata';
import { Client } from './protocol';
import { Hub, VIEWS } from './hub';
import { ElrsStore, type ElrsLink } from './look/elrs';
import { Sticks } from './look/ElrsPanel';
import { BANDS, cellAt, coverage, gridFor, is24, makeAxis, regrid, visible, type Axis, type Grid, type Hide } from './ovaxis';
import { ADAPTERS, LANES, LINKS, layoutOf, takePlaces, type Box, type Layout } from './ovlayout';

const FINE = 1600; // the cells over 2.4 GHz, and over the rest: at most this many each, and one a canvas pixel
const SLACK_MHZ = 0.1; // a row over a range's end by less than this is within it
const SMOOTH = 0.7; // the average's smoothing (the app's default)
const WIN_S = 300; // the waterfall's time
const HEARD_MS = 60_000; // lines and lanes: what was heard within this; the lanes fade over it
const PAIR_MS = 10_000; // two adapters compared (shading, difference, readout) only where both heard within this
const HOLD_MS = 5000; // the waterfall holds an adapter's newest value at least this long (a sweep: longer)
const KEEP_MS = 10_000; // an adapter that closed keeps its place this long, and the axis a range nobody is tuned to any more (a sweep: longer)
const IDLE_MS = 3000; // the pointer hides after this without a move
const ELRS_GONE = 10; // s: a lost link shows this long
const STALL_MS = 3000; // an adapter open and no row for this long: "no data for N s"
const BUSY_TAU_MS = 60_000; // a channel's busy share: over about this long
const BUSY_DB = 6; // busy: this far over the adapter's floor (its quietest fifth within FLOOR_MHZ each side)
const FLOOR_MHZ = 120; // (the noise itself runs up to 9 dB over one floor for all of 6 GHz, 5.5 over this one)
const CH5 = [...RANGES['5'].groups, ...RANGES['6'].groups].filter((g) => !g.out).flatMap((g) => g.chans); // 5 and 6 GHz Wi-Fi channels (68-96 are none)
const CH24_ALL = RANGES['2.4'].groups[0].chans;
const CH24 = [1, 6, 11]; // (2.4 GHz channels overlap: the three that do not)
const mhzOf = (c: number) => centre(c) / 1e6;
const LO = -90, HI = -10; // the scale (dB per MHz at the input)
const GROUND = 0xff0a0704, EMPTY = 0xff120e08; // the page (#04070a: a break), a cell not heard (#080e12)

type View = { hide: Hide; mean: boolean };
const STORE = 'wsdr-overview';

const clamp = (v: number, a: number, b: number) => Math.min(b, Math.max(a, v));
const minus = (v: number) => (v < 0 ? `−${-v}` : `${v}`);
const same = (a: unknown, b: unknown) => JSON.stringify(a) === JSON.stringify(b);
const timeAt = (t: number) => new Date(t).toTimeString().slice(0, 8);
function loadView(): View {
  try {
    const v = JSON.parse(localStorage.getItem(STORE) ?? 'null');
    return { hide: v?.hide === '2.4' || v?.hide === '5' ? v.hide : '', mean: !!v?.mean };
  } catch {
    return { hide: '', mean: false }; // (no storage)
  }
}
// a rectangle with its corners cut by c
const cutRect = (x0: number, y0: number, x1: number, y1: number, c: number) =>
  `M${x0 + c} ${y0}H${x1 - c}L${x1} ${y0 + c}V${y1 - c}L${x1 - c} ${y1}H${x0 + c}L${x0} ${y1 - c}V${y0 + c}Z`;
const put = (b: Box): CSSProperties => ({ left: b.x, top: b.y, width: b.w, height: b.h, lineHeight: `${b.h}px` });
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
  cnt: new Uint8Array(n), a: new Int16Array(n), b: new Int16Array(n), peak: new Float32Array(n), cellCol: new Uint32Array(n), cellVal: new Float32Array(n) as Float32Array,
});

// The ELRS links heard, each in its place until ELRS_GONE after its last packet
function Links({ elrs, l }: { elrs: ElrsStore; l: Layout }) {
  const [links, setLinks] = useState<ElrsLink[]>([]);
  const places = useRef<(number | null)[]>(Array(LINKS).fill(null));
  useEffect(() => {
    const id = setInterval(() => {
      const now = elrs.links(performance.now()).filter((x) => x.quiet < ELRS_GONE);
      places.current = takePlaces(places.current, now.map((x) => x.id));
      setLinks(now);
    }, 250);
    return () => clearInterval(id);
  }, [elrs]);
  const g = l.gim, c = l.cut, edge = cutRect(0.5, 0.5, g - 0.5, g - 0.5, c);
  return (
    <>
      {links.length > LINKS && <div className="ov-small" style={put(l.more)}>+{links.length - LINKS} link{links.length > LINKS + 1 ? 's' : ''}</div>}
      {places.current.map((id, i) => {
        const x = links.find((k) => k.id === id);
        if (!x) return null;
        const state = x.lost ? 'lost' : x.arm === null ? '' : x.arm ? 'armed' : 'disarmed', volts = x.tlm.battery?.volts;
        return (
          <div key={id} role="group" aria-label="ELRS link" className={`ov-link ${state}`} style={{ ...put(l.links[i]), lineHeight: `${Math.round(1.75 * l.u)}px` }}>
            <div className="ov-sticks" style={{ height: g }}>
              {[0, 1].map((k) => (
                <svg key={k} width={g} height={g} aria-hidden="true">
                  <path className="halo" d={edge} />
                  <path d={edge} />
                  <path className="cross" d={`M${g / 2} ${c}V${g - c}M${c} ${g / 2}H${g - c}`} />
                </svg>
              ))}
              <div><Sticks elrs={elrs} id={x.id} /></div>
            </div>
            <span><b>{x.txDb === null ? '–' : minus(Math.round(x.txDb))}</b> dB</span>
            <span><b>{x.seen}</b> %</span>
            <span className={x.telemetry || x.lost ? '' : 'ov-old'}>{volts !== undefined && <><b>{volts.toFixed(1)}</b> V</>}</span>
            <span className="ov-arm">{state}</span>
          </div>
        );
      })}
    </>
  );
}

export function Overview() {
  const [elrs] = useState(() => new ElrsStore());
  const st = useRef({
    stations: new Map<number, Station>(),
    places: Array(ADAPTERS).fill(null) as (number | null)[], // the streams that have a lane, a line and a colour
    planOn: false, plan: [] as [number, number][], // the plan's stretches (MHz)
    ranges: [] as [number, number][], grid: gridFor([], 1, 0), ...perCell(0), // what runs, its cells (setAxis changes them)
    rows: [] as Float32Array[], wfH: 0, lastRow: 0, // the waterfall's rows (as acc), newest first, one a CSS px, for a waterfall this high; since when acc gathers
    pass: new Map<number, Pass>(), // stream -> its sweep's pass and how long one takes
    laneImg: null as ImageData | null, rowImg: null as ImageData | null,
    up: false, lost: 0, fatal: '', reloads: false, // the socket; when it went down; why it gave up (the app was updated); a reload is due
    raf: 0, drawn: 0, view: { hide: '', mean: false } as View, l: layoutOf(0, 0),
  });
  const [view, setView] = useState<View>(loadView);
  const [win, setWin] = useState(() => ({ w: window.innerWidth, h: window.innerHeight }));
  const [ax, setAx] = useState(() => makeAxis(visible([], view.hide)));
  const [hover, setHover] = useState<{ x: number; y: number } | null>(null); // the pointer: px into the plots; how far down the waterfall (0..1; else outside)
  const [idle, setIdle] = useState(false);
  const [, setTick] = useState(0);
  const spRef = useRef<HTMLCanvasElement>(null), lnRef = useRef<HTMLCanvasElement>(null), wfRef = useRef<HTMLCanvasElement>(null);
  const moved = useRef(Date.now());
  const axis = useRef<Axis>(ax); // (setAxis changes both: the next row or frame may come before React draws)
  const l = layoutOf(win.w, win.h);
  Object.assign(st.current, { view, l });

  const station = (stream: number) => {
    const m = st.current.stations;
    let s = m.get(stream);
    if (!s) m.set(stream, (s = newStation(stream, st.current.grid.n)));
    return s;
  };
  const kOf = (f: number) => cellAt(st.current.grid, f);
  // the ranges that run, and the axis over those not hidden: what was heard moves to the cells of their grid. df: the bins
  // of a row not taken in yet (Hz)
  const setAxis = (ranges: [number, number][], df = 0) => {
    const t = st.current, from = t.grid, bin = Math.max(df, ...shown(Date.now()).map((s) => s.df)) / 1e6;
    const vis = visible(ranges, t.view.hide), to = gridFor(ranges, bin, Math.min(FINE, wfRef.current?.width ?? FINE));
    const moves = !same(to.parts, from.parts);
    if (!moves && same(axis.current.ranges, vis)) return;
    t.ranges = ranges;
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
    setAx((axis.current = makeAxis(vis)));
  };
  // the adapters: those open, by stream
  const shown = (now: number) => [...st.current.stations.values()].filter((s) => s.open || now - s.last < KEEP_MS).sort((a, b) => a.stream - b.stream);
  const revisit = (s: Station) => st.current.pass.get(s.stream)?.revisit ?? 0;
  const sweeps = (s: Station, now: number) => s.sweeping || (revisit(s) > 0 && now - s.last < HOLD_MS);

  // this frame's per-cell facts (into the reused arrays in st)
  function cellPass(list: Station[], now: number) {
    const t = st.current;
    for (let k = 0; k < t.grid.n; k++) {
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
        // (a row outside what runs: the ranges grow at once)
        const c = (r.f0 + (r.df * r.bins) / 2) / 1e6, half = (EDGE * r.df * r.bins) / 1e6 - SLACK_MHZ;
        if (kOf(c - half) < 0 || kOf(c + half) < 0) {
          const more = coverage([...t.ranges, [c - half, c + half]]); // (no wider than now: the row only reaches over a band's end)
          if (!same(more, t.ranges)) setAxis(more, r.df);
        }
        const { grid, acc } = t, { n } = grid, w = ingestRow(s, r, (f) => cellAt(grid, f / 1e6), SMOOTH);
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

  // once a second: the axis, the places, the busy shares, the text
  useEffect(() => {
    const id = setInterval(() => {
      const t = st.current, now = Date.now(), list = shown(now), g = t.grid;
      // the axis: the plan, what each adapter is tuned to, and what it came to within a sweep's pass
      const spans: [number, number][] = [...t.plan];
      for (const s of list) {
        if (s.open && !s.sweeping && s.centre && s.fs) spans.push([(s.centre - EDGE * s.fs) / 1e6, (s.centre + EDGE * s.fs) / 1e6]);
        // (a sweep's first pass: how long one takes is not known yet; hops: the app's Sweep, which retunes step by step.
        // Counted back from its last row: one that falls silent keeps its range)
        const p = t.pass.get(s.stream), keep = p && !p.revisit && (s.sweeping || p.hops.size > 1) ? HEARD_MS : Math.max(KEEP_MS, 2 * revisit(s));
        for (let k = 0; k < g.n; k++) if (s.at[k] && s.last - s.at[k] < keep) spans.push([g.f[k], g.f[k] + g.w[k]]); // (coverage takes the extent)
      }
      if (t.up && spans.length) setAxis(coverage(spans)); // (nothing runs: what was heard stays)
      // (new ones in the Fleet view's order: its adapters, then the views')
      t.places = takePlaces(t.places, [...list].sort((a, b) => Number(a.stream < VIEWS) - Number(b.stream < VIEWS)).map((s) => s.stream));
      cellPass(list, now);
      const { n, f: cells } = t.grid;
      // the busy shares: each cell heard since it was last counted, busy if an adapter that heard it there
      // heard it BUSY_DB over its own floor (adapters' floors differ: gain, calibration, a gapped capture)
      // (per band too: 2.4 GHz is far louder than 5 GHz, one floor over both made all of 2.4 GHz busy; a floor
      // each 10 MHz)
      const band = (f: number) => BANDS.findIndex(([a, b]) => f >= a && f < b);
      const floorAt = (s: Station, c: number) => {
        const own: number[] = [];
        for (let k = 0; k < n; k++) {
          const f = cells[k];
          if (Math.abs(f - c) < FLOOR_MHZ && band(f) === band(c) && now - s.at[k] < HEARD_MS && Number.isFinite(s.val[k])) own.push(s.val[k]);
        }
        return own.length > 10 ? own.sort((x, y) => x - y)[Math.floor(own.length * 0.2)] : NaN;
      };
      let at = NaN, floors: number[] = [];
      for (let k = 0; k < n; k++) {
        const f = cells[k], c = Math.floor(f / 10) * 10 + 5;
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
      const { n } = t.grid, H = t.l.wf.h, rowMs = (WIN_S * 1000) / H;
      if (!t.lastRow) t.lastRow = now;
      let added = 0;
      while (now - t.lastRow >= rowMs && added < H) {
        // the cells an adapter did not come to in this row: its newest value, while that is within two
        // of its passes and a row, and at least HOLD_MS (a sweep's row is whole, as the Sweep view's row a
        // pass, and a node's link pausing a few seconds leaves no stripes; a stopped sweep's go after 30 s).
        // Every row added (a late tick adds two)
        for (const s of shown(now)) {
          const hold = Math.min(30_000, Math.max(HOLD_MS, 2 * revisit(s) + rowMs));
          for (let k = 0; k < n; k++) {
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

  // the pointer hides after IDLE_MS still; F: full screen; the screen stays awake
  useEffect(() => {
    const wake = () => {
      moved.current = Date.now();
      setIdle(false);
    };
    const key = (e: globalThis.KeyboardEvent) => {
      if ((e.key === 'f' || e.key === 'F') && !e.ctrlKey && !e.metaKey && !e.altKey) fullscreen();
    };
    const id = setInterval(() => {
      if (Date.now() - moved.current > IDLE_MS) setIdle(true);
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

  useEffect(() => {
    const size = () => setWin({ w: window.innerWidth, h: window.innerHeight }); // (a new object also when only the pixel ratio changed: drawn again)
    window.addEventListener('resize', size);
    return () => window.removeEventListener('resize', size);
  }, []);
  // a band shown or hidden; a new axis, size or max | mean: the waterfall again from its rows, the rest at once
  useEffect(() => setAxis(st.current.ranges), [view.hide]); // eslint-disable-line react-hooks/exhaustive-deps
  useLayoutEffect(() => {
    paintWaterfall(true);
    requestDraw();
  }, [ax, view.mean, win]); // eslint-disable-line react-hooks/exhaustive-deps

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

  // the cells each canvas column covers, from k0 up to before k1 (k0 -1: a break, -2: nothing runs there), per width, axis
  // and grid; and of those the one with the highest value (-1: none has one)
  const colCache = useRef({ w: 0, ax: null as Axis | null, grid: null as Grid | null, k0: new Int32Array(0), k1: new Int32Array(0) });
  function columns(w: number) {
    const a = axis.current, { grid } = st.current, was = colCache.current;
    if (was.w === w && was.ax === a && was.grid === grid) return was;
    const k0 = new Int32Array(w).fill(-1), k1 = new Int32Array(w);
    for (let x = 0; x < w; x++) {
      const f = a.fAt((x + 0.5) / w);
      if (f === null) continue;
      const k = cellAt(grid, f), lo = cellAt(grid, a.fAt(x / w) ?? f), hi = cellAt(grid, a.fAt((x + 1) / w) ?? f);
      [k0[x], k1[x]] = k < 0 ? [-2, 0] : [lo < 0 ? k : lo, Math.max(k + 1, hi)];
    }
    return (colCache.current = { w, ax: a, grid, k0, k1 });
  }
  function highest(v: Float32Array, off: number, k0: number, k1: number) {
    let top = -1;
    for (let k = k0; k < k1; k++) if (Number.isFinite(v[off + k]) && !(top >= 0 && v[off + top] >= v[off + k])) top = k;
    return top;
  }

  // the waterfall's canvas: all rows (a new axis or size: into one image), or `added` new ones scrolled in
  function paintWaterfall(all: boolean, added = 0) {
    const c = wfRef.current;
    if (!c) return;
    // (a whole number of device px a row, rd: at a fractional pixel ratio a scroll and a full repaint
    // then agree, the canvas stretched to its CSS height)
    const t = st.current, d = window.devicePixelRatio || 1, rd = Math.max(1, Math.round(d));
    const H = t.l.wf.h, w = Math.round(t.l.wf.w * d);
    if (c.width !== w || c.height !== H * rd) {
      [c.width, c.height] = [w, H * rd];
      all = true;
    }
    // (another height: each row to where its time is now; copies, as a row that leaves is the next one's buffer)
    if (t.wfH && t.wfH !== H) t.rows = Array.from({ length: Math.round((t.rows.length * H) / t.wfH) }, (_, y) => t.rows[Math.floor((y * t.wfH) / H)].slice());
    t.wfH = H;
    const { k0, k1 } = columns(w), half = t.view.mean ? 0 : t.grid.n;
    const g = c.getContext('2d')!;
    // a row's pixels (its mean or its max half) into px from line y0, rh lines
    const line = (row: Float32Array | undefined, px: Uint32Array, y0: number, rh: number) => {
      for (let x = 0; x < w; x++) {
        const k = row ? highest(row, half, k0[x], k1[x]) : -1;
        px[y0 * w + x] = k0[x] === -1 ? GROUND : k >= 0 ? heatPx(row![half + k], LO, HI) : EMPTY;
      }
      for (let y = 1; y < rh; y++) px.copyWithin((y0 + y) * w, y0 * w, (y0 + 1) * w);
    };
    if (all) {
      const img = g.createImageData(w, c.height), px = new Uint32Array(img.data.buffer);
      for (let y = 0; y < H; y++) line(t.rows[y], px, y * rd, rd);
      g.putImageData(img, 0, 0);
    } else if (added) {
      const dy = added * rd;
      g.drawImage(c, 0, 0, w, c.height - dy, 0, dy, w, c.height - dy);
      if (!t.rowImg || t.rowImg.width !== w || t.rowImg.height !== rd) t.rowImg = g.createImageData(w, rd);
      const px = new Uint32Array(t.rowImg.data.buffer);
      for (let y = 0; y < added && y < t.rows.length; y++) {
        line(t.rows[y], px, 0, rd);
        g.putImageData(t.rowImg, 0, y * rd);
      }
    }
  }

  function draw() {
    const sp = spRef.current, ln = lnRef.current;
    if (!sp || !ln) return;
    const t = st.current, now = Date.now(), list = shown(now), d = window.devicePixelRatio || 1, a = axis.current;
    fit(sp, d);
    fit(ln, d);
    cellPass(list, now);
    const xOf = (f: number) => a.X(f) * sp.width;
    // spectrum: breaks; shaded where two adapters hear the same MHz; the grid; the max; each adapter's line
    const c = sp.getContext('2d')!, H = sp.height, yOf = (v: number) => H * (1 - (clamp(v, LO, HI) - LO) / (HI - LO));
    c.fillStyle = '#04070a';
    c.fillRect(0, 0, sp.width, H);
    c.fillStyle = '#080e12';
    for (const p of a.parts) c.fillRect(xOf(p.a), 0, xOf(p.b) - xOf(p.a), H);
    c.fillStyle = 'rgba(200,240,255,0.06)';
    const { f, w, n } = t.grid, seen = (k: number) => !!a.partOf(f[k] + w[k] / 2); // (not in a hidden band)
    const starts = new Set(t.grid.parts.map((p) => p.off)); // (a part's first cell: after a break)
    for (let i = 0; i < n; i++) {
      if (t.cnt[i] < 2 || !seen(i)) continue;
      const from = i;
      while (i + 1 < n && !starts.has(i + 1) && t.cnt[i + 1] > 1) i++;
      c.fillRect(xOf(f[from]), 0, xOf(f[i] + w[i]) - xOf(f[from]), H);
    }
    c.fillStyle = '#12303a';
    const hair = Math.max(1, Math.round(d));
    for (const p of a.parts) for (const v of LEVELS) c.fillRect(xOf(p.a), Math.round(yOf(v)), xOf(p.b) - xOf(p.a), hair);
    for (const f of mhzTicks(a, t.l)) c.fillRect(Math.round(xOf(f)), 0, hair, H);
    // a line through each cell's centre (a new stroke at a gap or a break); its glow: the same line once more, wide and faint
    c.lineJoin = 'round';
    const line = (val: (k: number) => number, colour: string, width: number, glow = false) => {
      c.strokeStyle = colour;
      c.beginPath();
      let on = false;
      for (let k = 0; k < n; k++) {
        const v = val(k);
        on &&= !starts.has(k);
        if (!Number.isFinite(v) || !seen(k)) {
          on = false;
          continue;
        }
        const x = xOf(f[k] + w[k] / 2);
        if (on) c.lineTo(x, yOf(v));
        else c.moveTo(x, yOf(v));
        on = true;
      }
      if (glow) {
        c.globalAlpha = 0.2;
        c.lineWidth = 4 * width * d;
        c.stroke();
        c.globalAlpha = 1;
      }
      c.lineWidth = width * d;
      c.stroke();
    };
    line((k) => t.peak[k], '#78909a', 1);
    const placed = t.places.map((p) => list.find((s) => s.stream === p));
    placed.forEach((s, i) => s && line((k) => (now - s.at[k] < HEARD_MS ? s.val[k] : NaN), COLOURS[i], t.l.u / 12, now - s.last < STALL_MS));
    // lanes: per lane a colour per cell, one pixel line of it, copied down; a dark line between lanes
    const lw = ln.width, { k0, k1 } = columns(lw);
    if (!t.laneImg || t.laneImg.width !== lw || t.laneImg.height !== ln.height) t.laneImg = ln.getContext('2d')!.createImageData(lw, ln.height);
    const px = new Uint32Array(t.laneImg.data.buffer), lh = ln.height / LANES, { cellCol, cellVal } = t;
    px.fill(GROUND);
    for (let ri = 0; ri < LANES; ri++) {
      const of = ri === 0 ? list : placed[ri - 2] ? [placed[ri - 2]!] : [];
      cellVal.fill(NaN);
      for (let k = 0; k < n; k++) {
        let p = EMPTY;
        if (ri === 1) {
          const a = list[t.a[k]], b = list[t.b[k]]; // (the first two heard there)
          if (t.cnt[k] > 1 && levelsCompare(a, b)) [p, cellVal[k]] = [diffPx(a.val[k] - b.val[k]), Math.abs(a.val[k] - b.val[k])];
        } else {
          let v = NaN, age = Infinity;
          for (const s of of) {
            const ag = now - s.at[k], x = t.view.mean ? s.val[k] : s.pk[k];
            if (ag >= HEARD_MS || !Number.isFinite(x)) continue;
            if (!(x <= v)) v = x;
            age = Math.min(age, ag);
          }
          if (Number.isFinite(v)) [p, cellVal[k]] = [fadePx(heatPx(v, LO, HI), age, HEARD_MS), v];
        }
        cellCol[k] = p;
      }
      const y0 = Math.round(ri * lh), y1 = Math.round((ri + 1) * lh) - 2 * hair;
      for (let x = 0; x < lw; x++) {
        const k = highest(cellVal, 0, k0[x], k1[x]);
        px[y0 * lw + x] = k0[x] === -1 ? GROUND : k < 0 ? EMPTY : cellCol[k];
      }
      for (let y = y0 + 1; y < y1; y++) px.copyWithin(y * lw, y0 * lw, (y0 + 1) * lw);
    }
    ln.getContext('2d')!.putImageData(t.laneImg, 0, 0);
  }

  // ---- the view: which bands, max or mean (kept on this PC)
  const change = (v: View) => {
    setView(v);
    try {
      localStorage.setItem(STORE, JSON.stringify(v));
    } catch {
      /* (no storage: for this visit only) */
    }
  };
  // both bands, max, and the picture from here on (the radios and the app go on as they are)
  const reset = () => {
    const t = st.current;
    for (const s of t.stations.values()) for (const v of [s.val, s.prev, s.pk]) v.fill(NaN);
    t.rows = [];
    t.acc.fill(NaN);
    for (const v of [t.busy, t.busyAt]) v.fill(0);
    change({ hide: '', mean: false });
    paintWaterfall(true);
    requestDraw();
  };

  // ---- what the text says (once a second, and on a move)
  const t = st.current, now = Date.now(), list = shown(now), placed = t.places.map((p) => list.find((s) => s.stream === p));
  // (a node's adapters all carry its name: where two shown do, each goes by its MAC's end, as this PC's)
  const nameOf = (s: Station) => (s.mac && list.some((o) => o !== s && o.name === s.name) ? `…${s.mac.slice(-5)}` : s.name);
  const silent = (s: Station) => now - s.last > STALL_MS;
  const live = t.up && !t.fatal && list.length > 0, lastRow = Math.max(0, ...list.map((s) => s.last));
  const [mode, status] = t.fatal ? ['warn', 'wsdr-studio was updated']
    : !t.up ? ['warn', `No connection${t.lost ? ` since ${timeAt(t.lost).slice(0, 5)}` : ''}`]
    : !live ? ['off', 'Not running']
    : list.every(silent) ? ['warn', lastRow ? `No data for ${Math.round((now - lastRow) / 1000)} s` : 'No data yet']
    : ['on', `${t.planOn ? 'Fleet' : list.some((s) => sweeps(s, now)) ? 'Sweep' : 'Live'} · ${list.length} adapter${list.length === 1 ? '' : 's'}${list.length > ADAPTERS ? `, ${ADAPTERS} shown` : ''}`];
  const at = (f: number) => l.spec.x + Math.round(ax.X(f) * l.spec.w);
  // the channels that have room: of 5 and 6 GHz every one, every second, ...; of 2.4 GHz those that do not overlap
  const perMHz = (f: number) => (ax.partOf(f)?.sc ?? 0) * l.spec.w;
  const chans = [
    ...CH24.filter((c) => c === 6 || perMHz(mhzOf(c)) * 25 >= 2.2 * l.u),
    ...CH5.filter((c, i) => { const w = (perMHz(mhzOf(c)) * 20) / l.u; return i % (w >= 2.2 ? 1 : w >= 1.1 ? 2 : w >= 0.55 ? 4 : 8) === 0; }),
  ].filter((c) => ax.partOf(mhzOf(c)));
  // the busiest channel of each switch's bands (of what runs)
  const busiest = (of: number[]) => of
    .map((c) => {
      // (only what was heard within HEARD_MS, and most of the channel: one no adapter listens to any more keeps its last share)
      const f = mhzOf(c), p = t.grid.parts.find((q) => f >= q.a && f < q.b);
      let s = 0, mhz = 0;
      if (p)
        for (let k = kOf(Math.max(p.a, f - 9)), end = Math.min(p.b, f + 10); k < t.grid.n && t.grid.f[k] < end; k++) {
          if (now - t.busyAt[k] >= HEARD_MS) continue;
          s += t.busy[k] * p.cell;
          mhz += p.cell;
        }
      return { c, p: mhz > 9.5 ? s / 19 : 0 };
    })
    .reduce((a, b) => (b.p > a.p ? b : a), { c: 0, p: 0.05 });

  // under the pointer: the MHz and channel, each lane's level (as its column shows it: the highest of its cells), over the
  // waterfall when that was and only the level of that moment (its rows are all that is kept)
  const f = hover && ax.fAt((hover.x + 0.5) / l.spec.w), dpr = window.devicePixelRatio || 1, cols = columns(Math.round(l.spec.w * dpr));
  const px = hover ? Math.floor((hover.x + 0.5) * dpr) : -1, [k0, k1] = cols.k0[px] >= 0 ? [cols.k0[px], cols.k1[px]] : [0, 0];
  const past = hover && hover.y >= 0 && hover.y < 1 ? hover.y : null, then = past === null ? undefined : t.rows[Math.floor(past * l.wf.h)];
  const half = view.mean ? 0 : t.grid.n, was = then ? highest(then, half, k0, k1) : -1;
  const level = (of: Station[]) => {
    let top = NaN;
    for (const s of of)
      for (let k = k0; k < k1; k++) {
        const v = (view.mean ? s.val : s.pk)[k];
        if (now - s.at[k] < HEARD_MS && Number.isFinite(v) && !(v <= top)) top = v;
      }
    return top;
  };
  const apart = () => {
    let top = NaN;
    for (let k = k0; k < k1; k++) {
      const [a, b] = list.filter((s) => now - s.at[k] < PAIR_MS && Number.isFinite(s.val[k])); // (as the difference lane)
      if (a && b && levelsCompare(a, b) && !(Math.abs(a.val[k] - b.val[k]) <= Math.abs(top))) top = a.val[k] - b.val[k];
    }
    return top;
  };
  const fmt = (v: number, digits = 0) => (Number.isFinite(v) ? minus(+v.toFixed(digits)) : '–');
  const chanAt = (f: number) => (f < 3000 ? CH24_ALL.find((c) => Math.abs(mhzOf(c) - f) <= 2) : CH5.find((c) => Math.abs(mhzOf(c) - f) <= 10));
  const chan = f === null ? undefined : chanAt(f);
  const onMove = (e: MouseEvent) => {
    const r = e.currentTarget.getBoundingClientRect(), x = e.clientX - r.left - l.spec.x, y = e.clientY - r.top;
    setHover(x >= 0 && x < l.spec.w && y >= l.spec.y && y < l.mhz.y ? { x, y: (y - l.wf.y) / l.wf.h } : null);
  };
  const canvas = (b: Box): CSSProperties => ({ ...put(b), opacity: live ? 1 : 0.35 });
  const lane = (i: number): CSSProperties => put({ ...l.names, y: l.names.y + i * l.lane, h: l.lane - 2 });
  // the outline round the plots, its corners cut, and the lines between them
  const [x0, x1, y0, y1] = [l.spec.x - l.edge + 0.5, l.spec.x + l.spec.w + l.edge - 0.5, l.spec.y - l.edge + 0.5, l.lanes.y + l.lanes.h + l.edge - 0.5];
  const [d1, d2] = [l.wf.y, l.lanes.y].map((y) => Math.floor(y - l.gap / 2) + 0.5);
  const outline = `${cutRect(x0, y0, x1, y1, l.cut)}M${x0} ${d1}H${x1}M${x0} ${d2}H${l.W - l.u}`;
  const [used24, used5] = [true, false].map((x) => t.ranges.some(([f]) => is24(f) === x));
  const hid = (view.hide === '2.4' && used5) || (view.hide === '5' && used24) ? view.hide : ''; // what is hidden now (as ovaxis.ts visible())
  const bands: [Hide, string, number[], boolean, boolean][] = [['2.4', '2.4 GHz', CH24, used24, used5], ['5', '5 / 6 GHz', CH5, used5, used24]];
  const cutBox = (b: Box) => cutRect(0.5, 0.5, b.w - 0.5, b.h - 0.5, Math.round(0.4 * l.u));

  return (
    <div className={`ov${idle ? ' idle' : ''}`} onDoubleClick={(e) => !(e.target as Element).closest('button') && fullscreen()}>
      <main style={{ width: l.W, height: l.H, fontSize: l.u, '--small': `${l.small}px`, '--big': `${l.big}px` } as CSSProperties} onMouseMove={onMove} onMouseLeave={() => setHover(null)}>
        <div className="ov-app" style={put(l.app)}>wsdr-studio</div>
        <i className={`ov-dot ${mode}`} style={put(l.dot)} aria-hidden="true" />
        <div role="status" className={`ov-status ${mode}`} style={put(l.status)}>{status}</div>
        {bands.map(([id, name, of, used, other], i) => {
          // (the only one showing cannot be hidden)
          const on = hid !== id, locked = on && (hid !== '' || !other), top = busiest(of);
          return (
            <Fragment key={id}>
              <button className={`ov-band${on ? '' : ' off'}`} style={put(l.bands[i])} aria-pressed={on} aria-disabled={locked} title={locked ? undefined : `${on ? 'Hide' : 'Show'} ${name} on this page`}
                onClick={() => !locked && change({ ...view, hide: on ? id : '' })}>
                {!locked && <svg width={l.bands[i].w} height={l.bands[i].h} aria-hidden="true"><path d={cutBox(l.bands[i])} /></svg>}
                {name}
              </button>
              {live && on && (
                <div className="ov-busy" style={put(l.busy[i])}>
                  {!used ? <i>no adapter</i> : top.c > 0 && <><span>{bandOfChan(top.c) === '6' && '6 GHz '}ch {chName(top.c)}</span><b>{Math.round(top.p * 100)} %</b><i>busy</i></>}
                </div>
              )}
            </Fragment>
          );
        })}
        <button className="ov-reset" style={put(l.reset)} title="Both bands, max, and a fresh picture" onClick={reset}>
          <svg width={l.reset.w} height={l.reset.h} aria-hidden="true"><path d={cutBox(l.reset)} /></svg>reset
        </button>
        <div className="ov-clock" style={put(l.clock)}>{timeAt(now).slice(0, 5)}</div>

        <svg className="ov-lines" width={l.W} height={l.H} aria-hidden="true"><path className="halo" d={outline} /><path d={outline} /></svg>
        {chans.map((n) => <span key={n} className="ov-x ov-ch" style={{ left: at(mhzOf(n)), top: l.chans.y, lineHeight: `${l.chans.h}px` }}>{chName(n)}</span>)}
        {mhzTicks(ax, l).map((f) => <span key={f} className="ov-x" style={{ left: clamp(at(f), l.mhz.x + 1.1 * l.u, l.mhz.x + l.mhz.w - 1.1 * l.u), top: l.mhz.y, lineHeight: `${l.mhz.h}px` }}>{f}</span>)}
        {LEVELS.map((v) => <span key={v} className="ov-y" style={{ left: l.levels.x, width: l.levels.w, top: l.spec.y + Math.round((l.spec.h * (HI - v)) / (HI - LO)) }}>{minus(v)}</span>)}
        <span className="ov-unit" style={put(l.unit)}>MHz</span>
        <span className="ov-y first" style={{ left: l.times.x, width: l.times.w, top: l.times.y }}>now</span>
        <span className="ov-y last" style={{ left: l.times.x, width: l.times.w, top: l.times.y + l.times.h }}>−5 min</span>

        <canvas ref={spRef} style={canvas(l.spec)} role="img" aria-label="Spectrum: each adapter in its colour, the max in grey" />
        <canvas ref={wfRef} style={canvas(l.wf)} role="img" aria-label={`Waterfall, newest on top, the last 5 min: the ${view.mean ? 'mean' : 'max'} heard in each row`} />
        <canvas ref={lnRef} style={canvas(l.lanes)} role="img" aria-label="Lanes: all, the difference where two overlap, then each adapter" />
        {list.filter((s) => sweeps(s, now) && now - s.last < 1500 && ax.partOf((s.spanLo + s.spanHi) / 2e6)).map((s) => (
          <i key={s.stream} className="ov-sweep" style={{ left: at(s.spanLo / 1e6), width: Math.max(2, at(s.spanHi / 1e6) - at(s.spanLo / 1e6)), top: d1 - 0.5 - l.gap / 2, height: l.gap + 1 }} />
        ))}

        <div className="ov-lane" style={lane(0)}>
          <span>all</span>
          {[false, true].map((m) => <button key={`${m}`} aria-pressed={view.mean === m} onClick={() => change({ ...view, mean: m })}>{m ? 'mean' : 'max'}</button>)}
          {f !== null && <b>{fmt(past === null ? level(list) : was >= 0 ? then![half + was] : NaN)}</b>}
        </div>
        <div className="ov-lane" style={lane(1)}>
          <span>difference</span>
          {f !== null && past === null && <b>{fmt(apart(), 1)}</b>}
        </div>
        {placed.map((s, i) => s && (
          <div key={s.stream} className="ov-lane" style={{ ...lane(i + 2), color: COLOURS[i] }}>
            <span title={nameOf(s)}>{nameOf(s)}</span>
            {live && silent(s) ? <b className="warn">no data</b> : f !== null && past === null && <b>{fmt(level([s]))}</b>}
          </div>
        ))}
        {f !== null && (
          <>
            <b className="ov-small" style={put(l.at[0])}>{+f.toFixed(1)}</b>
            <span className="ov-small" style={put(l.at[1])}>{chan && `ch ${chName(chan)}`}</span>
            {past !== null && <b className="ov-small ov-when" style={put(l.at[2])}>{timeAt(now - past * WIN_S * 1000)}</b>}
          </>
        )}
        {hover && f !== null && <i className="ov-cursor" style={{ left: l.spec.x + Math.floor(hover.x), top: l.spec.y, height: l.lanes.y + l.lanes.h - l.spec.y }} />}
        <Links elrs={elrs} l={l} />

        {!live && (
          <div className="ov-msg" style={{ left: l.wf.x, width: l.wf.w, top: l.wf.y + l.wf.h / 2 }}>
            <h1>{t.fatal ? 'wsdr-studio was updated' : !t.up ? 'No connection to wsdr-studio' : 'Nothing is running'}</h1>
            <p>{t.fatal ? (t.reloads ? 'This page reloads to match it.' : 'Reload this page to match it.') : !t.up ? 'Is the app open on this PC? This page keeps trying.' : 'Start a sweep or the fleet in wsdr-studio.'}</p>
          </div>
        )}
      </main>
    </div>
  );
}

const LEVELS = [-20, -40, -60, -80]; // the marks on the scale
// the axis' MHz marks: on round MHz, as close as their text allows, in each part by its own width per MHz
function mhzTicks(ax: Axis, l: Layout) {
  const out: number[] = [];
  for (const p of ax.parts) {
    const step = [1, 2, 5, 10, 20, 50, 100, 200].find((s) => p.sc * l.spec.w * s >= 4.5 * l.u) ?? 500;
    for (let f = Math.ceil(p.a / step) * step; f <= p.b; f += step)
      if (!out.length || (ax.X(f) - ax.X(out[out.length - 1])) * l.spec.w >= 3 * l.u) out.push(f);
  }
  return out;
}

function fullscreen() {
  const p = document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen();
  void p?.catch(() => {});
}
