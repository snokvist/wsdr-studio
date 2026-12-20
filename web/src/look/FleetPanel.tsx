// SPDX-License-Identifier: GPL-2.0-only
// The Fleet's panel: what to look for, as two switches (the adapters set themselves up for it: fleetjobs.ts), and
// under each what it found: the ELRS links (ElrsPanel.tsx) and the analog video transmitters (analog.ts).
import { useEffect, useState } from 'react';
import { fpvChannels, videoStandard } from '../fpv';
import type { JobState, Want } from '../fleetjobs';
import { mhz } from '../util';
import type { AnalogStore } from './analog';
import { ElrsPanel } from './ElrsPanel';
import type { ElrsStore } from './elrs';
import type { Listen } from './index';

const NAME = { elrs: 'ELRS', analog: 'Analog video' };

function Found({ analog }: { analog: AnalogStore }) {
  const [list, setList] = useState(() => analog.list(Date.now()));
  useEffect(() => {
    const t = window.setInterval(() => setList(analog.list(Date.now())), 500);
    return () => window.clearInterval(t);
  }, [analog]);
  if (!list.length) return <span className="note" role="status">No transmitter found yet. It is listed here as soon as one is.</span>;
  return (
    <ul className="finds" aria-label="Analog video transmitters found">
      {list.map((x) => {
        const ch = fpvChannels(x.mhz).map((c) => c.split(' ')[0]);
        return (
          <li key={Math.round(x.mhz)} className={x.age > 10 ? 'dim' : undefined}>
            <b>{x.mhz.toFixed(0)} MHz</b>
            <span>
              {[ch.length ? ch.join(' or ') : 'no FPV channel', videoStandard(x.line).split(',')[0], x.db === null ? '' : `${x.db.toFixed(0)} dB`, x.age < 10 ? 'now' : `${x.age.toFixed(0)} s ago`].filter(Boolean).join(' · ')}
            </span>
            {x.copies.length > 0 && (
              <small title="A strong transmitter comes back much weaker about 40 MHz below and above it, in the adapters themselves. A real one just there, as weak as that, would be left out too: the plot marks the place">
                Much weaker at {x.copies.map((c) => c.toFixed(0)).join(' and ')} MHz: probably {x.copies.length > 1 ? 'copies' : 'a copy'} of it, not listed
              </small>
            )}
          </li>
        );
      })}
    </ul>
  );
}

export function FleetPanel(p: {
  listen: Listen | null; want: Want; setWant: (k: keyof Want, on: boolean) => void; analog: AnalogStore;
  elrs: ElrsStore; phrase: string; setPhrase: (x: string) => void;
}) {
  const { listen: l, want } = p;
  const one = (k: 'elrs' | 'analog') => {
    const s: JobState | undefined = l?.[k], on = want[k], cannot = l?.cannot[k] ?? '', other = k === 'elrs' ? 'analog' : 'elrs';
    const why = on ? cannot || s?.why : cannot || (l?.either && want[other] ? `There are adapters for one of the two only: switching this on switches ${NAME[other]} off.` : '');
    return (
      <>
        <button className={on ? 'toggle on' : 'toggle'} role="switch" aria-checked={on} disabled={!on && !!cannot} onClick={() => p.setWant(k, !on)}>
          <span className="tlabel">
            <b>{NAME[k]}</b>
            <small>{s?.text}</small>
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
      {want.analog && (
        <>
          {!!l?.analog.n && <Found analog={p.analog} />}
          <button className={want.low ? 'toggle mini on' : 'toggle mini'} role="switch" aria-checked={want.low} onClick={() => p.setWant('low', !want.low)}
            title={`Scan the low band's channels too (L1 to L8, from ${mhz(5362e6, 0)} MHz): each pass takes longer`}>
            <span>Low band too, 5362–5621 MHz</span>
            <span className="switch" aria-hidden="true">
              <i />
            </span>
          </button>
        </>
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
        <ElrsPanel views={l.views} extend={l.views.length > 1} fleet elrs={p.elrs} phrase={p.phrase} setPhrase={p.setPhrase}>{analog}</ElrsPanel>
      ) : (
        analog
      )}
    </>
  );
}
