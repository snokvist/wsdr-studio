// SPDX-License-Identifier: GPL-2.0-only
// The Fleet view's detail: one adapter's live rows at full resolution, here or on a hub's node, for the
// frequency clicked in the band, drawn as the Single view draws them (display.ts). A sweeping adapter's
// rows count only while its step holds that frequency, so the waterfall stays on one span; a staring
// adapter's all count. It only watches: the adapter goes on with its sweep or plan.
import { useEffect, useRef } from 'react';
import { Display, type DisplayOpts } from './display';
import type { Hub } from './hub';
import { mhz, type Scale } from './util';

// Auto scale: fitted to the rows once there are some, then again only when the fit is 10 dB or more off
// for two checks in a row (once a second), so the axis holds still
const FIT_MS = 1000;

export function BandDetail(p: {
  hub: Hub; stream: number; freq: number; label: string; colour: string;
  wfMode: 'max' | 'avg'; smooth: number; scale: Scale | null; // the user's scale; null: Auto
}) {
  const spRef = useRef<HTMLCanvasElement>(null);
  const wfRef = useRef<HTMLCanvasElement>(null);
  const display = useRef<Display | null>(null);
  const fit = useRef<{ scale: Scale | null; off: number }>({ scale: null, off: 0 });
  const opts: Partial<DisplayOpts> = {
    ...(p.scale ?? fit.current.scale ?? {}),
    wfMode: p.wfMode, smooth: p.smooth, colour: p.colour, pathColours: null, wfPath: 0,
    marker: p.freq, markerLabel: 'clicked', showAvg: true, showPeak: true, stitch: null,
    staleText: `Waiting for ${p.label} to come to ${mhz(p.freq, 1)} MHz`,
  };
  const optsRef = useRef(opts);
  const key = JSON.stringify(opts);
  useEffect(() => {
    optsRef.current = opts;
    display.current?.setOpts(opts);
  }, [key]); // eslint-disable-line react-hooks/exhaustive-deps

  useEffect(() => {
    const d = new Display(spRef.current!, wfRef.current!);
    display.current = d;
    fit.current = { scale: null, off: 0 };
    d.setOpts(optsRef.current);
    const ro = new ResizeObserver(() => d.resize());
    ro.observe(spRef.current!);
    ro.observe(wfRef.current!);
    d.resize();
    const unsubscribe = p.hub.subscribe({
      slot: null,
      any: (r) => {
        if (r.slot === p.stream && r.f0 <= p.freq && p.freq <= r.f0 + r.bins * r.df) d.push(r);
      },
    });
    const timer = window.setInterval(() => {
      const s = d.suggestRange(), f = fit.current;
      if (!s || p.scale) return;
      const cur = f.scale;
      const away = !cur || Math.abs(s.dbMin - cur.dbMin) >= 10 || Math.abs(s.dbMax - cur.dbMax) >= 10;
      if (!cur || (away && f.off)) {
        f.scale = s;
        f.off = 0;
        d.setOpts(s);
      } else {
        f.off = away ? 1 : 0;
      }
    }, FIT_MS);
    return () => {
      unsubscribe();
      window.clearInterval(timer);
      ro.disconnect();
      d.destroy();
    };
  }, [p.hub, p.stream, p.freq, p.scale]);

  return (
    <div className="band-detail-plots">
      <canvas ref={spRef} className="spectrum" />
      <canvas ref={wfRef} className="waterfall" />
    </div>
  );
}
