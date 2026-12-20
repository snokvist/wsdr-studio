// SPDX-License-Identifier: GPL-2.0-only
// The Fleet's panel: what to look for, as two switches (the adapters set themselves up for it: fleetjobs.ts), and
// under each what it found: the ELRS links (ElrsPanel.tsx), and on the table of analog FPV channels the video (analog.ts).
import { useEffect, useState } from 'react';
import { FPV_BANDS } from '../fpv';
import type { JobState, Want } from '../fleetjobs';
import { mhz } from '../util';
import type { AnalogStore } from './analog';
import { ElrsPanel } from './ElrsPanel';
import type { ElrsStore } from './elrs';
import type { Listen } from './index';

const NAME = { elrs: 'ELRS', analog: 'Analog video' };

// watched: the channel whose picture is shown (Hz)
type Watch = { watched: number | null; setWatched: (hz: number | null) => void };

// The analog FPV channels, as transmitters and goggles name them: press one for its picture; the scan lights those it
// hears video on. top: the highest channel a picture can be had of (Hz; 0: no adapter can).
function Channels({ analog, top, watched, setWatched }: { analog: AnalogStore; top: number } & Watch) {
  const [lit, setLit] = useState(() => analog.lit(Date.now()));
  useEffect(() => {
    const t = window.setInterval(() => setLit(analog.lit(Date.now())), 500);
    return () => window.clearInterval(t);
  }, [analog]);
  const why = top ? 'no adapter of this PC tunes that high' : 'the picture needs an adapter of this PC that shows 40 MHz without gaps, such as an 8812BU on USB 3';
  return (
    <table className="fpvch" aria-label="Analog FPV channels">
      <thead>
        <tr>
          <th aria-label="Band" />
          {[1, 2, 3, 4, 5, 6, 7, 8].map((n) => <th key={n} scope="col">{n}</th>)}
        </tr>
      </thead>
      <tbody>
        {Object.entries(FPV_BANDS).map(([band, chans]) => (
          <tr key={band}>
            <th scope="row">{band}</th>
            {chans.map((f, i) => {
              const l = lit.get(f), on = watched === f * 1e6, off = !on && f * 1e6 > top;
              const heard = !l ? '' : ` · video heard${l.db === null ? '' : `, ${l.db.toFixed(0)} dB over the noise`}${l.weak ? ', far weaker than the strongest: perhaps only an echo of it' : ''}`;
              return (
                <td key={f}>
                  <button className={[on && 'on', l && (l.weak ? 'weak' : 'lit')].filter(Boolean).join(' ')} aria-pressed={on} disabled={off}
                    aria-label={`${band}${i + 1}${heard}`} title={`${band}${i + 1}, ${f} MHz${heard} · ${off ? why : on ? 'close its picture' : 'show its picture'}`}
                    onClick={() => setWatched(on ? null : f * 1e6)}>
                    {f}
                  </button>
                </td>
              );
            })}
          </tr>
        ))}
      </tbody>
    </table>
  );
}

export function FleetPanel(p: {
  listen: Listen | null; want: Want; setWant: (k: keyof Want, on: boolean) => void; analog: AnalogStore;
  elrs: ElrsStore; phrase: string; setPhrase: (x: string) => void;
} & Watch) {
  const { listen: l, want } = p;
  const one = (k: 'elrs' | 'analog') => {
    const s: JobState | undefined = l?.[k], on = want[k], other = k === 'elrs' ? 'analog' : 'elrs';
    const paused = k === 'analog' && on && p.watched !== null && !s?.n; // (the only one that scans shows the picture)
    const why = paused ? '' : s?.why || (!on && l?.either && want[other] ? `There are adapters for one of the two only: switching this on switches ${NAME[other]} off.` : '');
    return (
      <>
        <button className={on ? 'toggle on' : 'toggle'} role="switch" aria-checked={on} disabled={!on && s?.usable === false} onClick={() => p.setWant(k, !on)}>
          <span className="tlabel">
            <b>{NAME[k]}</b>
            <small className={paused ? 'amber' : undefined}>{paused ? 'Scan paused while you watch' : s?.text}</small>
          </span>
          <span className="switch" aria-hidden="true">
            <i />
          </span>
        </button>
        {why && <span className="note warn">{why}</span>}
      </>
    );
  };
  const analog = (
    <section className="sbgroup" aria-label="Analog video">
      {one('analog')}
      <Channels analog={p.analog} top={l?.top ?? 0} watched={p.watched} setWatched={p.setWatched} />
      <span className="note">{want.analog ? 'Lit: video heard there. Press a channel for its picture.' : 'Press a channel for its picture. Switched on, the scan lights those with video on them.'}</span>
      {want.analog && (
        <button className={want.low ? 'toggle mini on' : 'toggle mini'} role="switch" aria-checked={want.low} onClick={() => p.setWant('low', !want.low)}
          title={`Scan the low band's channels too (L1 to L8, from ${mhz(5362e6, 0)} MHz): each pass takes longer`}>
          <span>Low band too, 5362–5621 MHz</span>
          <span className="switch" aria-hidden="true">
            <i />
          </span>
        </button>
      )}
      {!want.elrs && !want.analog && <span className="note">Switch on what you want to find: the adapters are set up for it. With neither on, they show the spectrum.</span>}
    </section>
  );
  return (
    <>
      <div className="dock-head">
        <h2>Look for</h2>
      </div>
      <section className="sbgroup" aria-label="ELRS">{one('elrs')}</section>
      {want.elrs && l?.views.length ? (
        <ElrsPanel views={l.views} fleet elrs={p.elrs} phrase={p.phrase} setPhrase={p.setPhrase}>{analog}</ElrsPanel>
      ) : (
        analog
      )}
    </>
  );
}
