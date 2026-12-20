// SPDX-License-Identifier: GPL-2.0-only
// A view's transmit strip (an MT7922 whose module allows it): what to send, where, how strong, how long; on air: how far, Stop.
import { useEffect, useState } from 'react';
import type { Caps, Status, TxFile } from './protocol';
import { mhz } from './util';

const SECONDS = [2, 5, 10, 30, 60];

export function Transmit(p: {
  tx: NonNullable<Caps['tx']>; onAir: Status['tx']; blocked: string | null; // why it can't start now
  ask: (args: Record<string, unknown>) => Promise<{ files?: TxFile[] }>;
}) {
  const [files, setFiles] = useState<TxFile[]>([]);
  const [signal, setSignal] = useState(''); // a recording's name; '': the test tone
  const [freq, setFreq] = useState(p.tx.freq);
  const [gain, setGain] = useState(0);
  const [seconds, setSeconds] = useState(5);
  const [asked, setAsked] = useState(false); // Start sent, not answered
  const { ask, onAir } = p;
  const list = () => void ask({ action: 'files' }).then((r) => setFiles(r.files ?? []), () => {});
  useEffect(() => {
    list();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);
  if (onAir)
    return (
      <div className="strip onair" role="status">
        <b>● ON AIR</b>
        <span>{mhz(onAir.freq, 0)} MHz · {Math.floor(onAir.sent)} of {onAir.seconds} s · receiving is paused</span>
        <button onClick={() => void ask({ action: 'stop' }).catch(() => {})}>■ Stop transmitting</button>
      </div>
    );
  const start = async () => {
    setAsked(true);
    try {
      await ask({ action: 'start', freq, seconds, gain_db: gain, file: signal || undefined });
      setGain(0); // the slider goes back to the lowest power after each start
    } catch {
      /* (a banner says why) */
    }
    setAsked(false);
  };
  return (
    <div className="strip">
      <label>
        <b>Transmit at</b>{' '}
        <select value={freq} onChange={(e) => setFreq(Number(e.target.value))}>
          {p.tx.freqs.map((f) => <option key={f} value={f}>{mhz(f, 0)} MHz</option>)}
        </select>
      </label>
      <label>
        Signal{' '}
        <select value={signal} onFocus={list} onChange={(e) => setSignal(e.target.value)}
          title="Recordings (SigMF) at 1 to 5.85 MS/s from the recordings folder can be sent; one that is shorter than the time repeats">
          <option value="">Test tone at {mhz(freq + 1e5)} MHz</option>
          {files.map((f) => (
            <option key={f.name} value={f.name}>{f.name} · {f.seconds.toFixed(1)} s</option>
          ))}
        </select>
      </label>
      <label title="Above the card's lowest power">
        Power <input type="range" min={0} max={p.tx.gain_max} step={0.5} value={gain} onChange={(e) => setGain(Number(e.target.value))} />{' '}
        {gain === 0 ? 'lowest' : `+${gain.toFixed(1)} dB`}
      </label>
      <label>
        Time{' '}
        <select value={seconds} onChange={(e) => setSeconds(Number(e.target.value))}>
          {SECONDS.map((s) => <option key={s} value={s}>{s} s</option>)}
        </select>
      </label>
      <button className="rec" disabled={asked || p.blocked !== null} title={p.blocked ?? 'Goes on the air in a second or two'} onClick={() => void start()}>
        {asked ? 'Starting…' : 'Transmit'}
      </button>
    </div>
  );
}
