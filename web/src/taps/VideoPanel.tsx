// SPDX-License-Identifier: GPL-2.0-only
// The video tap's panel: the analog video transmitter's picture (a clicked analog video mark, or a channel
// pressed in the Fleet), with what the decoder found (its standard, colour, how many lines hold their sync).
import { useEffect, useRef, useState } from 'react';
import type { TapPanelProps } from './index';
import { STRIP, decodeVideo, toRgba, toStrip, type VideoField } from './video';

const STATE: Record<string, string> = {
  span: 'The picture needs a continuous 20 or 40 MS/s span (an 8812BU on USB 3). Pick one of those spans.',
  outside: 'The transmitter is outside the span: tune closer to it.',
  searching: 'Looking for the picture’s sync…',
};

export function VideoPanel(p: TapPanelProps) {
  const ref = useRef<HTMLCanvasElement>(null);
  const [big, setBig] = useState(false);

  useEffect(() => {
    const key = (e: KeyboardEvent) => {
      if (e.key !== 'Escape' || e.defaultPrevented) return;
      e.preventDefault(); // (one Esc, one panel: the other view's stays)
      p.onClose();
    };
    window.addEventListener('keydown', key);
    return () => window.removeEventListener('keydown', key);
  }, [p.onClose]); // eslint-disable-line react-hooks/exhaustive-deps

  // the newest field, drawn once per screen refresh (fields that arrive in between are skipped)
  useEffect(() => {
    let next: VideoField | null = null, img: ImageData | null = null, strip: ImageData | null = null, raf = 0;
    p.frames((f) => {
      const v = decodeVideo(f.buf);
      if (v) next = v;
    });
    const draw = () => {
      raf = requestAnimationFrame(draw);
      const cv = ref.current, f = next;
      if (!cv || !f) return;
      next = null;
      if (cv.width !== f.width + STRIP || cv.height !== f.height) {
        cv.width = f.width + STRIP;
        cv.height = f.height;
      }
      const c = cv.getContext('2d');
      if (!c) return;
      if (!img || img.width !== f.width || img.height !== f.height) img = c.createImageData(f.width, f.height);
      toRgba(f, img.data);
      c.putImageData(img, 0, 0);
      if (!strip || strip.height !== f.height) strip = c.createImageData(STRIP, f.height);
      toStrip(f, strip.data);
      c.putImageData(strip, f.width, 0);
    };
    raf = requestAnimationFrame(draw);
    return () => {
      cancelAnimationFrame(raf);
      p.frames(null);
    };
  }, [p.frames]); // eslint-disable-line react-hooks/exhaustive-deps

  const s = p.status;
  const state = s?.on ? s.state ?? 'searching' : null;
  const locked = state === 'locked';
  const lock = typeof s?.lock === 'number' ? Math.round(s.lock * 100) : 0;
  // A weak signal held by the decoder: few lines find their own sync pulse, so the share says little
  const held = s?.held === true;
  const fields = typeof s?.fields === 'number' ? s.fields : 0;
  // Both antennas joined: each one's signal-to-noise, so a missing or turned-away one shows
  const ant = s?.antennas as { a: number; b: number } | undefined, db = (x: number) => (x > -20 ? `${x.toFixed(0)} dB` : 'too weak to read');
  // Several adapters' pictures merged into this one: how many gave to it, and this adapter's share
  const merge = s?.merge as { share: number; of: number } | undefined;
  return (
    <aside className={`inspector video${big ? ' big' : ''}`} aria-label="Analog video">
      <header>
        <b>Analog video · {(p.watch.freq / 1e6).toFixed(0)} MHz</b>
        <span className="spacer" />
        <button className={p.comb ? 'x on' : 'x'} onClick={() => p.setComb(!p.comb)} aria-pressed={p.comb}
          title={p.comb ? 'Comb filter on: less false colour on fine detail, a little more grain. Click for the notch' : 'Comb filter off (notch): less grain, false colour on fine detail. Click for the comb'}>
          Comb
        </button>
        <button className="x" onClick={() => setBig(!big)} title={big ? 'Smaller' : 'Larger (over the plots)'} aria-label={big ? 'Smaller' : 'Larger'}>
          {big ? '⤡' : '⤢'}
        </button>
        <button className="x" onClick={p.onClose} title="Close (Esc)" aria-label="Close">
          ×
        </button>
      </header>
      <canvas ref={ref} className={locked ? 'pic' : 'pic idle'} style={{ aspectRatio: `${(4 / 3) * ((720 + STRIP) / 720)}` }}
        title="The strip at the right: how clean each line came out (green clean, yellow noisy, red very noisy, grey not received)" />
      {locked ? (
        <p className="note">
          {String(s?.std || '')} · {s?.colour ? 'colour' : 'black and white'} · {held ? 'weak signal, held' : `${lock} % of lines locked`} · {fields.toFixed(0)} fields/s
          {typeof s?.sync_snr === 'number' ? ` · sync S/N ${s.sync_snr.toFixed(0)} dB` : ''}
          {ant ? ` · antennas A ${db(ant.a)}, B ${db(ant.b)}` : ''}
          {merge && merge.of > 1 ? ` · ${merge.of} adapters merged, ${Math.round(merge.share * 100)} % from this one` : ''}
          {s?.dropped ? ` · ${s.dropped} banks skipped (the decoder fell behind)` : ''}
        </p>
      ) : s?.state === 'error' ? (
        <p className="note">The decoder stopped: {String(s.error ?? 'error')}</p>
      ) : (
        <p className="note">{state ? STATE[state] ?? state : 'Starting…'}</p>
      )}
    </aside>
  );
}
