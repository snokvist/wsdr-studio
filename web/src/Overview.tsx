// SPDX-License-Identifier: GPL-2.0-only
// The overview (http://127.0.0.1:PORT/overview): a page that only shows what runs, for a second screen or a
// wall. The app runs the radios; this page watches on a socket that cannot change anything (server.h
// /ws/view). It shows every adapter that streams (the fleet's, a sweep's, a view's), as the Fleet view's
// model has it (fleetdata.ts):
//   spectrum   each adapter's line in its colour, the max (the merged floating peak) in grey
//   lanes      all of them merged, each adapter (faded by age), where two overlap their difference; max or
//              mean (the floating peak or the average), as the Fleet view's lanes
//   waterfall  the last 5 min, newest on top: each row the strongest heard in it, nothing where nothing was
// over an axis of only what runs (ovaxis.ts). Each area can move up or down and the dividers resize
// them (the tools show while the pointer is over an area); the layout stays on this PC. After 3 s
// without a move the pointer and the tools hide. Double-click or F: full screen. The screen stays awake
// while something runs.
import { useEffect, useLayoutEffect, useRef, useState, type KeyboardEvent, type MouseEvent, type PointerEvent, type ReactNode } from 'react';
import { RANGES } from './bands';
import { TURBO } from './colormap';
import { COLOURS, ingestRow, mergedFrom, mergedPeak, newStation, stationEvent, type Station } from './fleetdata';
import { Hub } from './hub';
import { BANDS, coverage, makeAxis, sameRanges, type Axis } from './ovaxis';
import { gappedPct } from './util';

const LO = BANDS[0][0], N = BANDS[1][1] - LO; // cell k: LO + k .. LO + k + 1 MHz (both bands, one array)
const SMOOTH = 0.7; // the average's smoothing (the app's default)
const WIN_S = 300; // the waterfall's time
const HEARD_MS = 60_000; // lines and lanes: what was heard within this; the lanes fade over it
const IDLE_MS = 3000; // the pointer and the tools hide after this without a move
const STALL_MS = 3000; // an adapter open and no row for this long: "no data for N s"
const BUSY_TAU_MS = 60_000; // a channel's busy share: over about this long
const BUSY_DB = 6; // busy: this far over the adapter's floor (its quietest fifth)
const CH5 = RANGES['5'].groups.filter((g) => !g.out).flatMap((g) => g.chans); // Wi-Fi channels (68-96 are none)
const CH24 = [1, 6, 11]; // (2.4 GHz channels overlap: the three that do not)
const fOfCh = (c: number) => (c <= 14 ? 2407 + 5 * c : 5000 + 5 * c);

type AreaId = 'spec' | 'lanes' | 'wf';
type Layout = { order: AreaId[]; spec: number; lane: number }; // sizes in em; the waterfall takes the rest
const LAYOUT: Layout = { order: ['spec', 'lanes', 'wf'], spec: 18, lane: 1.5 };
const SIZE = { spec: [5, 60], lane: [0.8, 4] } as const;
const STORE = 'wsdr-overview-layout';
const NAME: Record<AreaId, string> = { spec: 'spectrum', lanes: 'lanes', wf: 'waterfall' };

function loadLayout(): Layout {
  try {
    const l = JSON.parse(localStorage.getItem(STORE) ?? 'null');
    if (l && Array.isArray(l.order) && l.order.length === 3 && LAYOUT.order.every((k) => l.order.includes(k)))
      return { order: l.order, spec: clamp(+l.spec || LAYOUT.spec, ...SIZE.spec), lane: clamp(+l.lane || LAYOUT.lane, ...SIZE.lane) };
  } catch {
    /* (no storage, or not ours: the default) */
  }
  return LAYOUT;
}
const clamp = (v: number, a: number, b: number) => Math.min(b, Math.max(a, v));
const minus = (v: number) => (v < 0 ? `−${-v}` : `${v}`);
const hhmmss = (t: number) => new Date(t).toTimeString().slice(0, 8);
const lanesParam = () => (new URLSearchParams(location.search).get('lanes') === 'mean' ? 'mean' : 'max');

type Lane = { kind: 'all' } | { kind: 'ad'; s: Station } | { kind: 'diff' };

export function Overview() {
  const hub = useRef<Hub | null>(null);
  const st = useRef({
    stations: new Map<number, Station>(),
    span: new Map<number, [number, number, number]>(), // stream -> its last row's MHz and when (the sweep's place)
    planOn: false, plan: [] as [number, number][], // the plan's stretches (MHz)
    acc: new Float32Array(N).fill(NaN), lastRow: 0, // the waterfall row being gathered, since when
    rows: [] as Float32Array[], // newest first, one a CSS px
    busy: new Float32Array(N), busyAt: new Float64Array(N), // per MHz: the busy share and when it was last counted
    scale: { lo: -100, hi: -40, set: false },
    up: false, lost: 0, // the socket; when it went down
    raf: 0, drawn: 0,
  });
  const [lanesMode, setLanesMode] = useState<'max' | 'mean'>(lanesParam);
  const [layout, setLayoutState] = useState<Layout>(loadLayout);
  const [ranges, setRanges] = useState<[number, number][]>([]);
  const [hover, setHover] = useState<number | null>(null);
  const [idle, setIdle] = useState(false);
  const [, setTick] = useState(0);
  const [plotW, setPlotW] = useState(1200);
  const [em, setEm] = useState(14);
  const spRef = useRef<HTMLCanvasElement>(null), lnRef = useRef<HTMLCanvasElement>(null), wfRef = useRef<HTMLCanvasElement>(null);
  const mainRef = useRef<HTMLElement>(null), rootRef = useRef<HTMLDivElement>(null);
  const drag = useRef<{ j: number; y: number; base: Layout } | null>(null);
  const moved = useRef(Date.now());
  const axis = useRef<Axis>(makeAxis([]));
  const lanesRef = useRef(lanesMode);
  lanesRef.current = lanesMode;
  const axisNow = makeAxis(ranges);
  axis.current = axisNow;

  const station = (stream: number) => {
    const m = st.current.stations;
    let s = m.get(stream);
    if (!s) m.set(stream, (s = newStation(stream, N)));
    return s;
  };
  // the adapters shown: those heard within HEARD_MS, by stream; their colours by place
  const shown = (now = Date.now()) => [...st.current.stations.values()].filter((s) => now - s.last < HEARD_MS).sort((a, b) => a.stream - b.stream);
  const colourOf = (list: Station[], s: Station) => COLOURS[list.indexOf(s) % COLOURS.length];

  // the socket: every live row of every stream into its station, and into the waterfall row being gathered
  useEffect(() => {
    const h = new Hub(true);
    hub.current = h;
    const off = h.subscribe({
      slot: null,
      any: (r) => {
        const s = station(r.slot), t = st.current;
        if (!ingestRow(s, r, LO * 1e6, N, SMOOTH)) return;
        const k0 = Math.max(0, Math.floor(r.f0 / 1e6 - LO)), k1 = Math.min(N - 1, Math.floor((r.f0 + r.bins * r.df) / 1e6 - LO));
        for (let k = k0; k <= k1; k++) if (s.at[k] === s.lastWhen && !(s.val[k] <= t.acc[k])) t.acc[k] = s.val[k];
        t.span.set(r.slot, [r.f0 / 1e6, (r.f0 + r.bins * r.df) / 1e6, Date.now()]);
        requestDraw();
      },
      connection: (up) => {
        const t = st.current;
        t.up = up;
        if (!up) t.lost = Date.now();
        // (each time the socket comes up: the hub's nodes send rows while someone watches)
        if (up) void h.request('fleet', { watch: true }).catch(() => {});
        setTick((x) => x + 1);
      },
      event: (e) => {
        const t = st.current;
        if (e.type === 'plan') {
          t.planOn = !!e.on;
          t.plan = e.on && Array.isArray(e.stretches) ? e.stretches.map(([a, b]: [number, number]) => [a / 1e6, b / 1e6]) : [];
          return;
        }
        if (typeof e.slot === 'number') stationEvent(station(e.slot), e);
      },
    });
    h.start();
    return () => {
      off();
      h.stop();
    };
  }, []); // eslint-disable-line react-hooks/exhaustive-deps

  // once a second: the axis, the scale, the busy shares, the text
  useEffect(() => {
    const id = setInterval(() => {
      const t = st.current, now = Date.now(), list = shown(now);
      // the axis: what was heard within the waterfall's time, and the plan
      const spans: [number, number][] = [...t.plan];
      for (const s of t.stations.values()) {
        if (now - s.last > WIN_S * 1000) continue;
        let a = -1, b = -1;
        for (let k = 0; k < N; k++) if (now - s.at[k] < WIN_S * 1000) (a < 0 && (a = k), (b = k));
        if (a >= 0) spans.push([LO + a, LO + b + 1]);
      }
      const next = coverage(spans);
      setRanges((r) => (sameRanges(r, next) ? r : next));
      // the scale: the merged floor to over its peak, in 5 dB steps; it moves on a new peak or 10 dB off
      const vals: number[] = [];
      let top = -Infinity;
      for (const p of axis.current.parts)
        for (let f = p.a; f < p.b; f++) {
          const k = f - LO, v = mergedFrom(list, k, now, HEARD_MS)[0], pk = mergedPeak(list, k, now, HEARD_MS);
          if (Number.isFinite(v)) vals.push(v);
          if (Number.isFinite(pk)) top = Math.max(top, pk);
        }
      if (vals.length > 10) {
        vals.sort((a, b) => a - b);
        const lo = Math.floor((vals[Math.floor(vals.length * 0.2)] - 8) / 5) * 5, hi = Math.max(lo + 30, Math.ceil((top + 5) / 5) * 5);
        const sc = t.scale;
        if (!sc.set || hi > sc.hi || Math.abs(lo - sc.lo) >= 10 || sc.hi - hi >= 10) {
          t.scale = { lo, hi, set: true };
          paintWaterfall(true);
        }
      }
      // the busy shares: each MHz heard since it was last counted, busy if an adapter that heard it there
      // heard it BUSY_DB over its own floor (adapters' floors differ: gain, calibration, a gapped capture)
      const floors = new Map<Station, number>();
      for (const s of list) {
        const own: number[] = [];
        for (const p of axis.current.parts) for (let k = p.a - LO; k < p.b - LO; k++) if (now - s.at[k] < HEARD_MS && Number.isFinite(s.val[k])) own.push(s.val[k]);
        if (own.length > 10) floors.set(s, own.sort((a, b) => a - b)[Math.floor(own.length * 0.2)]);
      }
      for (const p of axis.current.parts)
        for (let k = p.a - LO; k < p.b - LO; k++) {
          let heard = false, ind = 0;
          for (const s of list) {
            const fl = floors.get(s);
            if (fl === undefined || now - s.at[k] >= 1000 || !Number.isFinite(s.val[k])) continue;
            heard = true;
            if (s.val[k] > fl + BUSY_DB) ind = 1;
          }
          if (!heard) continue;
          const dt = t.busyAt[k] ? now - t.busyAt[k] : Infinity;
          t.busy[k] += (1 - Math.exp(-dt / BUSY_TAU_MS)) * (ind - t.busy[k]);
          t.busyAt[k] = now;
        }
      setTick((x) => x + 1);
    }, 1000);
    return () => clearInterval(id);
  }, []); // eslint-disable-line react-hooks/exhaustive-deps

  // the waterfall: a row each WIN_S / its height, scrolled in
  useEffect(() => {
    const id = setInterval(() => {
      const t = st.current, c = wfRef.current, now = Date.now();
      if (!c) return;
      const H = Math.max(1, c.clientHeight), rowMs = (WIN_S * 1000) / H;
      if (!t.lastRow) t.lastRow = now;
      let added = 0;
      while (now - t.lastRow >= rowMs && added < H) {
        t.rows.unshift(t.acc);
        t.acc = new Float32Array(N).fill(NaN);
        t.lastRow += rowMs;
        added++;
      }
      if (now - t.lastRow >= rowMs) t.lastRow = now; // (a stall longer than the whole waterfall)
      if (t.rows.length > H) t.rows.length = H;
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
    let lock: WakeLockSentinel | null = null, want = false;
    const sync = async () => {
      const t = st.current;
      want = document.visibilityState === 'visible' && t.up && shown().length > 0;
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

  // the plot's width and the text size (for the labels that fit)
  useLayoutEffect(() => {
    const c = spRef.current, m = mainRef.current;
    if (!c || !m) return;
    const ro = new ResizeObserver(() => {
      setPlotW(c.clientWidth);
      setEm(parseFloat(getComputedStyle(m).fontSize) || 14);
      paintWaterfall(true);
      requestDraw();
    });
    ro.observe(c);
    ro.observe(m);
    return () => ro.disconnect();
  }, []); // eslint-disable-line react-hooks/exhaustive-deps
  // a new axis, layout or lanes mode: drawn again at once
  useEffect(() => {
    paintWaterfall(true);
    requestDraw();
  }, [ranges, layout, lanesMode]); // eslint-disable-line react-hooks/exhaustive-deps

  function requestDraw() {
    const t = st.current;
    if (t.raf) return;
    // (at most 10 a second: a wall screen need not spend more)
    const wait = Math.max(0, 100 - (performance.now() - t.drawn));
    t.raf = window.setTimeout(() => requestAnimationFrame(() => {
      t.raf = 0;
      t.drawn = performance.now();
      draw();
    }), wait);
  }

  // the waterfall's canvas: all rows (a new scale, axis or size), or `added` new ones scrolled in
  function paintWaterfall(all: boolean, added = 0) {
    const c = wfRef.current;
    if (!c) return;
    const t = st.current, d = window.devicePixelRatio || 1;
    const w = Math.max(1, Math.round(c.clientWidth * d)), H = Math.max(1, c.clientHeight), h = Math.round(H * d);
    if (c.width !== w || c.height !== h) {
      [c.width, c.height] = [w, h];
      all = true;
    }
    if (t.rows.length > H) t.rows.length = H;
    const g = c.getContext('2d')!, col = columns(w), { lo, hi } = t.scale;
    const paint = (row: Float32Array, y: number) => {
      const y0 = Math.round(y * d), rh = Math.max(1, Math.round((y + 1) * d) - y0);
      const img = g.createImageData(w, rh), px = new Uint32Array(img.data.buffer);
      for (let x = 0; x < w; x++) {
        const k = col[x], v = k < 0 ? NaN : row[k];
        const p = k < 0 ? 0xff130e0b : Number.isFinite(v) ? TURBO[clamp(Math.round(((v - lo) / (hi - lo)) * 255), 0, 255)] : 0xff1c1510;
        for (let yy = 0; yy < rh; yy++) px[yy * w + x] = p;
      }
      g.putImageData(img, 0, y0);
    };
    if (all) {
      g.fillStyle = '#10151c';
      g.fillRect(0, 0, w, h);
      t.rows.forEach(paint);
    } else if (added) {
      const dy = Math.round(added * d);
      g.drawImage(c, 0, 0, w, h - dy, 0, dy, w, h - dy);
      for (let y = 0; y < added && y < t.rows.length; y++) paint(t.rows[y], y);
    }
  }

  // each canvas column's MHz cell (-1: a break)
  const colCache = useRef<{ key: string; col: Int32Array }>({ key: '', col: new Int32Array(0) });
  function columns(w: number) {
    const ax = axis.current, key = `${w}:${ax.parts.map((p) => `${p.a}-${p.b}`).join(',')}`;
    if (colCache.current.key !== key) {
      const col = new Int32Array(w);
      for (let x = 0; x < w; x++) {
        const f = ax.fAt((x + 0.5) / w);
        col[x] = f == null ? -1 : clamp(f, ax.partOf(f)!.a, ax.partOf(f)!.b - 1) - LO;
      }
      colCache.current = { key, col };
    }
    return colCache.current.col;
  }

  // the lane rows: all (several adapters), each adapter, the difference where two overlap
  function laneRows(list: Station[], now: number): Lane[] {
    const overlap = list.length > 1 && axis.current.parts.some((p) => {
      for (let f = p.a; f < p.b; f++) if (heardBy(list, f - LO, now).length > 1) return true;
      return false;
    });
    return [...(list.length > 1 ? [{ kind: 'all' } as Lane] : []), ...list.map((s) => ({ kind: 'ad', s }) as Lane), ...(overlap ? [{ kind: 'diff' } as Lane] : [])];
  }
  const heardBy = (list: Station[], k: number, now: number) => list.filter((s) => now - s.at[k] < HEARD_MS && Number.isFinite(s.val[k]));

  function draw() {
    const sp = spRef.current, ln = lnRef.current;
    if (!sp || !ln) return;
    const t = st.current, now = Date.now(), list = shown(now), d = window.devicePixelRatio || 1, { lo, hi } = t.scale;
    for (const c of [sp, ln]) {
      const w = Math.max(1, Math.round(c.clientWidth * d)), h = Math.max(1, Math.round(c.clientHeight * d));
      if (c.width !== w || c.height !== h) [c.width, c.height] = [w, h];
    }
    const w = sp.width, col = columns(w);
    // spectrum
    const c = sp.getContext('2d')!, H = sp.height, yOf = (v: number) => H * (1 - (clamp(v, lo, hi) - lo) / (hi - lo));
    c.fillStyle = '#10151c';
    c.fillRect(0, 0, w, H);
    c.fillStyle = '#0b0e13';
    for (let x = 0; x < w; x++) if (col[x] < 0) c.fillRect(x, 0, 1, H);
    c.fillStyle = 'rgba(169,184,201,0.1)'; // where two adapters hear the same MHz
    for (let x = 0; x < w; x++) if (col[x] >= 0 && heardBy(list, col[x], now).length > 1) c.fillRect(x, 0, 1, H);
    c.fillStyle = '#1d2733';
    for (const v of ticks(lo, hi)) c.fillRect(0, Math.round(yOf(v)), w, Math.max(1, Math.round(d)));
    const line = (val: (k: number) => number, colour: string, width: number) => {
      c.strokeStyle = colour;
      c.lineWidth = width * d;
      c.beginPath();
      let pen = false;
      for (let x = 0; x < w; x++) {
        const v = col[x] < 0 ? NaN : val(col[x]);
        if (!Number.isFinite(v)) {
          pen = false;
          continue;
        }
        if (pen) c.lineTo(x + 0.5, yOf(v));
        else c.moveTo(x + 0.5, yOf(v));
        pen = true;
      }
      c.stroke();
    };
    line((k) => mergedPeak(list, k, now, HEARD_MS), '#8d99a8', 1);
    for (const s of list) line((k) => (now - s.at[k] < HEARD_MS ? s.val[k] : NaN), colourOf(list, s), 1.5);
    // lanes
    const rows = laneRows(list, now), g = ln.getContext('2d')!, lh = ln.height / Math.max(1, rows.length);
    const img = g.createImageData(ln.width, ln.height), px = new Uint32Array(img.data.buffer), mean = lanesRef.current === 'mean';
    const NONE = 0xff1c1712, GAP = 0xff130e0b;
    const heat = (v: number, age: number) => {
      const p = TURBO[clamp(Math.round(((v - lo) / (hi - lo)) * 255), 0, 255)], fade = Math.max(0.2, 1 - (0.8 * age) / HEARD_MS);
      return (0xff << 24) | (Math.round(((p >> 16) & 0xff) * fade) << 16) | (Math.round(((p >> 8) & 0xff) * fade) << 8) | Math.round((p & 0xff) * fade);
    };
    const lw = ln.width, lcol = columns(lw);
    rows.forEach((r, ri) => {
      const y0 = Math.round(ri * lh), y1 = Math.round((ri + 1) * lh), y2 = y1 - Math.max(1, Math.round(d)); // (a gap between lanes)
      for (let x = 0; x < lw; x++) {
        const k = lcol[x];
        let p = k < 0 ? GAP : NONE;
        if (k >= 0 && r.kind === 'diff') {
          const [a, b] = heardBy(list, k, now);
          if (a && b) { // (the first two heard there: a above b red, below blue, equal white; ±12 dB full colour)
            const q = clamp((a.val[k] - b.val[k]) / 12, -1, 1);
            p = (0xff << 24) | ((q < 0 ? 255 : Math.round(255 * (1 - q))) << 16) | (Math.round(255 * (1 - Math.abs(q))) << 8) | (q > 0 ? 255 : Math.round(255 * (1 + q)));
          }
        } else if (k >= 0) {
          let v = NaN, age = Infinity;
          for (const s of r.kind === 'all' ? list : r.kind === 'ad' ? [r.s] : []) {
            const a = now - s.at[k];
            if (a >= HEARD_MS) continue;
            const x = mean ? s.val[k] : s.pk[k];
            if (!(x <= v)) v = x;
            age = Math.min(age, a);
          }
          if (Number.isFinite(v)) p = heat(v, age);
        }
        for (let y = y0; y < y2; y++) px[y * lw + x] = p;
        for (let y = Math.max(y0, y2); y < y1; y++) px[y * lw + x] = GAP;
      }
    });
    g.putImageData(img, 0, 0);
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
  // the divider between places j and j+1 sizes the area above it, or the one below when that is the waterfall
  const resized = (j: number, dy: number, base: Layout, nLanes: number): Layout => {
    const up = base.order[j], target = up !== 'wf' ? up : base.order[j + 1], sign = up !== 'wf' ? 1 : -1;
    if (target === 'spec') return { ...base, spec: clamp(base.spec + (sign * dy) / em, ...SIZE.spec) };
    if (target === 'lanes') return { ...base, lane: clamp(base.lane + (sign * dy) / em / Math.max(1, nLanes), ...SIZE.lane) };
    return base;
  };
  const pickLanes = (v: 'max' | 'mean') => {
    setLanesMode(v);
    const u = new URL(location.href);
    u.searchParams.set('lanes', v);
    history.replaceState(null, '', u); // (a reload or a bookmark keeps it)
  };

  // ---- what the text says (once a second, and on a move)
  const t = st.current, now = Date.now(), list = shown(now), ax = axisNow;
  const open = [...t.stations.values()].filter((s) => s.open);
  const lastRow = Math.max(0, ...[...t.stations.values()].map((s) => s.last));
  const running = t.up && (list.length > 0 || open.length > 0);
  const stalled = running && now - lastRow > STALL_MS;
  const rows = laneRows(list, now), laneH = layout.lane * em;
  const sweeping = list.filter((s) => s.sweeping);
  const status = !t.up ? 'No connection' : !running ? 'Not running'
    : `${t.planOn ? 'Fleet' : sweeping.length ? 'Sweep' : 'Live'} · ${list.length} adapter${list.length === 1 ? '' : 's'}`;
  const age = !t.up ? (t.lost ? `no data since ${hhmmss(t.lost)}` : '') : stalled ? `no data for ${Math.round((now - lastRow) / 1000)} s` : '';
  const pxPerMHz = plotW * ax.sc;
  const chEm = (pxPerMHz * 20) / em, chs = CH5.filter((c, i) => ax.partOf(fOfCh(c)) && (chEm >= 2.2 || i % (chEm >= 1.1 ? 2 : chEm >= 0.55 ? 4 : 8) === 0));
  const ch24 = ax.partOf(2437) ? (pxPerMHz * 25 >= 2.2 * em ? CH24 : [6]) : [];
  const mStep = [50, 100, 200, 250, 500].find((s) => pxPerMHz * s >= 5.5 * em) ?? 500;
  const mTicks = ax.parts
    .flatMap((p) => (p.b - p.a < mStep ? [p.a] : Array.from({ length: Math.floor(p.b / mStep) - Math.ceil(p.a / mStep) + 1 }, (_, i) => (Math.ceil(p.a / mStep) + i) * mStep)))
    .filter((f) => ax.X(f) <= 1 - (2.5 * em) / Math.max(1, plotW)); // (none under "MHz")
  const pctOf = (s: Station) => (s.gapped ? ` ${gappedPct(s.fs, s.usb3, s.shipUs)} %` : '');
  let apart = '';
  if (rows.some((r) => r.kind === 'diff')) {
    let sum = 0, cnt = 0;
    for (const p of ax.parts)
      for (let f = p.a; f < p.b; f++) {
        const [a, b] = heardBy(list, f - LO, now);
        if (a && b) (sum += a.val[f - LO] - b.val[f - LO]), cnt++;
      }
    apart = cnt ? `${Math.abs(sum / cnt).toFixed(1)} dB apart` : 'difference';
  }
  const laneName = (r: Lane, i: number) =>
    (r.kind === 'all' ? 'all' : r.kind === 'diff' ? apart : r.s.name + pctOf(r.s)) + (i === 0 ? ` · ${lanesMode}` : '');
  const busiest = [...CH24, ...CH5].map((c) => [c, fOfCh(c)])
    .filter(([, f]) => ax.partOf(f) && list.length)
    .map(([c, f]) => {
      let s = 0;
      for (let k = f - 9 - LO; k <= f + 9 - LO; k++) s += t.busy[k];
      return { c, f, p: s / 19 };
    })
    .filter((b) => b.p >= 0.05)
    .sort((a, b) => b.p - a.p)
    .slice(0, 3);

  // the readout under the pointer
  let readout: { head: string; rows: [string, string, string][]; note: string } | null = null;
  if (hover != null && t.up && list.length) {
    const k = hover - LO, ch = hover < 3000 ? [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13].find((c) => Math.abs(fOfCh(c) - hover) <= 2) : CH5.find((c) => Math.abs(fOfCh(c) - hover) <= 10);
    const fmt = (v: number) => (Number.isFinite(v) ? `${minus(Math.round(v))} dB` : '–');
    const heard = heardBy(list, k, now), [a, b] = heard, g = list.find((s) => s.gapped && now - s.at[k] < HEARD_MS);
    readout = {
      head: `${hover} MHz${ch ? ` · ch ${ch}` : ''}`,
      rows: [
        ...list.map((s): [string, string, string] => [s.name, fmt(now - s.at[k] < HEARD_MS ? s.val[k] : NaN), colourOf(list, s)]),
        ['max', fmt(mergedPeak(list, k, now, HEARD_MS)), '#8d99a8'],
      ],
      note: [
        a && b ? `${a.name} reads ${Math.abs(a.val[k] - b.val[k]).toFixed(1)} dB ${a.val[k] < b.val[k] ? 'below' : 'above'} ${b.name} here.` : '',
        g ? `${g.name} hears${pctOf(g)} of the time (gapped).` : '',
      ].filter(Boolean).join(' '),
    };
  }
  const plotX = (f: number) => (mainRef.current && spRef.current ? spRef.current.getBoundingClientRect().left - mainRef.current.getBoundingClientRect().left : 0) + ax.X(f) * plotW;
  const sweepMarks = [...t.span.entries()]
    .map(([stream, [a, b, at]]) => ({ s: t.stations.get(stream), a, b, at }))
    .filter((m) => m.s?.sweeping && now - m.at < 1500 && list.includes(m.s));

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
    drag.current = { j, y: e.clientY, base: layout };
  };
  const dragMove = (e: PointerEvent) => {
    const dr = drag.current;
    if (dr) setLayoutState(resized(dr.j, e.clientY - dr.y, dr.base, rows.length));
  };
  const dragEnd = () => {
    if (!drag.current) return;
    drag.current = null;
    setLayout(layout);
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
  const live = t.up && running;
  const yTicks = ticks(t.scale.lo, t.scale.hi);

  return (
    <div className={`ov${idle ? ' idle' : ''}`} ref={rootRef} onDoubleClick={(e) => !(e.target as Element).closest('button, .ov-split, .ov-tools') && fullscreen()}>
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
              {chs.map((c) => <span key={c} style={{ left: `${ax.X(fOfCh(c)) * 100}%` }}>{c}</span>)}
              {ch24.map((c) => <span key={`2-${c}`} style={{ left: `${ax.X(fOfCh(c)) * 100}%` }}>{c}</span>)}
            </div>
            <span />
          </div>
          <section className="ov-row ov-area" aria-label="Spectrum" style={{ order: 2 + 2 * at('spec'), flex: `0 1 ${layout.spec}em`, minHeight: `${SIZE.spec[0]}em` }}>
            <div className="ov-y">{yTicks.map((v) => <span key={v} style={{ top: `${(1 - (v - t.scale.lo) / (t.scale.hi - t.scale.lo)) * 100}%` }}>{minus(v)}</span>)}</div>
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
              <canvas ref={lnRef} role="img" aria-label={`Lanes, ${lanesMode} per MHz: ${rows.map((r) => (r.kind === 'ad' ? r.s.name : r.kind)).join(', ')}`} />
              {tools('lanes', (
                <span className="ov-seg" role="radiogroup" aria-label="The lanes show">
                  {(['max', 'mean'] as const).map((v) => (
                    <button key={v} role="radio" aria-checked={lanesMode === v} onClick={() => pickLanes(v)}>{v}</button>
                  ))}
                </span>
              ))}
            </div>
            <div className="ov-names">
              {rows.map((r, i) => (
                <span key={r.kind === 'ad' ? r.s.stream : r.kind} title={laneName(r, i)} style={{ top: i * laneH, height: laneH, lineHeight: `${laneH}px`, color: r.kind === 'ad' ? colourOf(list, r.s) : undefined }}>{laneName(r, i)}</span>
              ))}
            </div>
          </section>
          {split(1)}
          <section className="ov-row ov-area" aria-label="Waterfall" style={{ order: 2 + 2 * at('wf'), flex: '1 1 0', minHeight: '6em' }}>
            <span />
            <div className="ov-cell">
              <canvas ref={wfRef} role="img" aria-label="Waterfall, newest on top, the last 5 min: the strongest heard in each row" />
              {sweepMarks.map((m) => (
                <span key={m.s!.stream} className="ov-sweep" style={{ left: `${ax.X(m.a) * 100}%`, width: `${(ax.X(m.b) - ax.X(m.a)) * 100}%` }} />
              ))}
              {tools('wf')}
            </div>
            <div className="ov-t"><span>{t.up ? 'now' : hhmmss(t.lost)}</span><span>−5 min</span></div>
          </section>
          <div className="ov-row ov-mhz">
            <span />
            <div>{mTicks.map((f) => <span key={f} style={{ left: `${ax.X(f) * 100}%` }}>{f}</span>)}</div>
            <span className="ov-unit">MHz</span>
          </div>
        </div>
        {readout && hover != null && (
          <>
            <div className="ov-cursor" style={{ left: plotX(hover) }} aria-hidden="true" />
            <div className="ov-readout" style={{ left: plotX(hover), transform: plotX(hover) + 21 * em > (mainRef.current?.clientWidth ?? 0) ? 'translateX(calc(-100% - 10px))' : 'translateX(10px)' }}>
              <div className="ov-readout-head">{readout.head}</div>
              {readout.rows.map(([l, v, c]) => <div key={l} className="ov-readout-row"><span style={{ color: c }}>{l}</span><span>{v}</span></div>)}
              {readout.note && <div className="ov-readout-note">{readout.note}</div>}
            </div>
          </>
        )}
        {!live && (
          <div className="ov-overlay">
            <div>
              <div className="ov-overlay-head">{!t.up ? 'No connection to wsdr-studio' : 'Nothing is running'}</div>
              <div>{!t.up ? 'Is the app open on this PC? This page tries again every few seconds.' : 'Start a sweep or the fleet in the wsdr-studio app. This page follows it by itself.'}</div>
            </div>
          </div>
        )}
      </main>
      <footer className="ov-foot">
        {busiest.map((b) => <span key={b.f}>{b.f < 3000 ? '2.4 GHz ' : ''}ch {b.c} <span className="ov-dim">{Math.round(b.p * 100)} % busy</span></span>)}
      </footer>
    </div>
  );
}

// three level marks over the scale, on whole 10 dB
function ticks(lo: number, hi: number) {
  const step = Math.max(10, Math.ceil((hi - lo) / 3 / 10) * 10), out: number[] = [];
  for (let v = Math.ceil((lo + 2) / step) * step; v <= hi - 2; v += step) out.push(v);
  return out;
}

function fullscreen() {
  const p = document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen();
  void p?.catch(() => {});
}
