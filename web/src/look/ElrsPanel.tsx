// SPDX-License-Identifier: GPL-2.0-only
// The ELRS family's panel (the dock at the right of the plots): the links found, and of the one picked its
// sticks, switches, telemetry, link figures and hop channels; before any is found, why (stopped, not on 2.4 GHz, a span
// that is not searched) or that it is searching. The figures are the store's (elrs.ts), read a few times a second,
// the sticks as their packets come.
import { Fragment, useEffect, useId, useState } from 'react';
import { EDGE } from '../fleetdata';
import { SLOT_NAME, mhz, searched, spanLabel } from '../util';
import { LINK_COLOUR, type ElrsLink, type ElrsStore } from './elrs';
import type { LookPanelProps, LookView } from './index';

const STICKS = ['Roll', 'Pitch', 'Throttle', 'Yaw']; // channels 1-4 (AETR)
const CRSF: Record<number, string> = { 0x02: 'GPS', 0x07: 'vertical speed', 0x09: 'altitude' }; // frames named, not read
// a number with a real minus sign, and no "−0"
const minus = (v: number, digits = 0) => {
  const s = v.toFixed(digits);
  return Number(s) === 0 ? s.replace('-', '') : s.replace('-', '−');
};
const lo = (v: LookView) => v.centre - v.fs / 2, hi = (v: LookView) => v.centre + v.fs / 2;
// what a view is called: 'view A', or the Fleet adapter's name; short: 'A'
const short = (v: LookView) => v.name ?? SLOT_NAME[v.slot];
const called = (v: LookView, cap = false) => v.name ?? `${cap ? 'V' : 'v'}iew ${SLOT_NAME[v.slot]}`;
const edges = (v: LookView) => `${mhz(lo(v), 0)}–${mhz(hi(v), 0)}`;
// hop channel k (2400.4 + k MHz, 0.8 MHz wide) is inside a view's span
const inSpan = (v: LookView, k: number) => lo(v) <= (2400 + k) * 1e6 && (2400.8 + k) * 1e6 <= hi(v);

// A stick's square
function Gimbal(p: { x: number; y: number; label: string; what: string }) {
  const at = (v: number) => `calc(7px + (100% - 14px) * ${(v / 1023).toFixed(3)})`;
  return (
    <div className="gcol">
      <div className="gimbal" role="img" aria-label={p.label}>
        <i style={{ left: at(p.x), top: at(1023 - p.y) }} />
      </div>
      <span>{p.what}</span>
    </div>
  );
}
// Both sticks from channels 1-4 (Mode 2: throttle and yaw on the left, pitch and roll on the right), also for the
// overview; values: with the list of the four numbers. They follow the link's packets, the other figures do not.
export function Sticks({ elrs, id, values }: { elrs: ElrsStore; id: number; values?: boolean }) {
  const [ch, setCh] = useState(() => elrs.sticks(id));
  useEffect(() => {
    const t = window.setInterval(() => setCh(elrs.sticks(id)), 20); // (the same array until a packet brings another: nothing is drawn then)
    return () => window.clearInterval(t);
  }, [elrs, id]);
  if (!ch) return null;
  const [roll, pitch, throttle, yaw] = ch;
  return (
    <>
      <Gimbal x={yaw} y={throttle} label={`Left stick: throttle ${throttle}, yaw ${yaw}`} what="throttle · yaw" />
      <Gimbal x={roll} y={pitch} label={`Right stick: pitch ${pitch}, roll ${roll}`} what="pitch · roll" />
      {values && (
        <dl>
          {STICKS.map((name, i) => (
            <Fragment key={name}>
              <dt>
                <span>{i + 1}</span>
                {name}
              </dt>
              <dd>{ch[i]}</dd>
            </Fragment>
          ))}
        </dl>
      )}
    </>
  );
}

const level = (db: number) => (
  <span className="level">
    <i aria-hidden="true">
      <b style={{ width: `${Math.max(0, Math.min(100, db * 2.5)).toFixed(0)}%` }} />
    </i>
    {minus(db)} dB
  </span>
);

export function ElrsPanel(p: LookPanelProps) {
  const { elrs } = p;
  const [links, setLinks] = useState<ElrsLink[]>(() => elrs.links(performance.now()));
  // its own timer: a link is lost, and the figures' windows move on, also when no event comes
  useEffect(() => {
    const t = window.setInterval(() => setLinks(elrs.links(performance.now())), 250);
    return () => window.clearInterval(t);
  }, [elrs]);
  const [pick, setPick] = useState<number | null>(null); // the link clicked (else: yours, else the first found that is not lost)
  const id = useId();
  const mine = links.find((l) => l.yours);
  const sel = links.find((l) => l.id === pick) ?? mine ?? links.find((l) => !l.lost) ?? links[0]; // (a link on the air before a lost one)
  const setPhrase = (text: string) => {
    p.setPhrase(text); // (the store knows the link it gives at once)
    const now = elrs.links(performance.now());
    setLinks(now);
    const m = now.find((l) => l.yours);
    if (m) setPick(m.id); // the phrase has come to match a link: that one is shown
  };

  // the views that run, those on 2.4 GHz, and those searched (a span without gaps)
  const open = p.views.filter((v) => v.open), on24 = open.filter((v) => v.centre < 3.7e9);
  const heard = on24.filter((v) => !v.sweeping && searched('elrs', v.fs, v.gapped));
  const cells = Array.from({ length: 80 }, (_, k) => heard.some((v) => inSpan(v, k)));
  const covered = cells.filter(Boolean).length;
  const count = (v: LookView) => cells.filter((_, k) => inSpan(v, k)).length;
  const names = p.fleet && heard.length > 1 ? `${heard.length} adapters` : heard.map(short).join(' and ');
  // (Compare: both views on one span: one bracket under the strip, not two on top of each other)
  const spans = heard.filter((v, i) => heard.findIndex((o) => o.centre === v.centre && o.fs === v.fs) === i);
  const sameSpan = heard.length > 1 && spans.length === 1;
  const out = cells.flatMap((inside, k) => (inside ? [] : [(2400.4 + k).toFixed(1)]));
  const outside = out.length && out.length <= 4 ? ` Outside ${heard.length > 1 ? 'them' : 'it'}: ${out.join(' and ')} MHz.` : '';
  // the Fleet's: there is no sidebar for its adapters, so the panel tunes them, over as much of the band as they
  // have, or when one is where it hears nothing; with three, also when all are weak in the middle (at their spans' edges)
  const three = p.fleet && open.length > 2;
  const spread = p.fleet && p.tune && open.length && (covered < (p.extend ? 78 : 40) || heard.length < open.length || (three && !heard.some((v) => Math.abs(v.centre - 2442e6) < EDGE * v.fs))) ? (
    <button onClick={() => p.tune?.(p.extend ? 2422e6 : 2442e6)}>{three ? 'Tune them to 2422, 2442 and 2462 MHz' : p.extend ? 'Tune them to 2422 and 2462 MHz' : 'Tune it to 2442 MHz'}</button>
  ) : null;
  const [dot, state] = links.length
    ? links.every((l) => l.lost) ? (heard.length ? ['dot warn', 'no packets'] : ['dot', open.length ? 'not listening' : 'stopped']) : ['dot ok', `${links.length} link${links.length > 1 ? 's' : ''}`]
    : ['dot', !open.length ? (p.fleet ? 'no adapter' : 'stopped') : open.every((v) => v.sweeping) ? 'sweeping' : !on24.length ? 'not on 2.4 GHz' : !heard.length ? 'span not searched' : 'searching…'];
  const head = (
    <div className="dock-head">
      <h2>ELRS</h2>
      <span className="muted">radio control · 2.4 GHz</span>
      <span className="spacer" />
      <span className="state">
        <span className={dot} />
        {state}
      </span>
    </div>
  );
  // No link, and no view that could find one: say why, and what to do
  const a = p.views[0];
  if (!links.length && !heard.length)
    return (
      <>
        {head}
        {!open.length && p.fleet ? (
          <div className="card" role="status">
            <h2>No adapter listens</h2>
            <p>Switch ELRS on for one or more adapters in the Fleet’s table. It is there for those that receive 2.4 GHz. Two with 40 MHz have the whole band; two on the same span miss less.</p>
          </div>
        ) : open.length > 0 && open.every((v) => v.sweeping) ? (
          <div className="card" role="status">
            <h2>{called(open[0], true)} is sweeping</h2>
            <p>ELRS needs adapters that stay on one span. Take them out of the plan (out in the Fleet’s table, then apply).</p>
          </div>
        ) : !open.length ? (
          <div className="card" role="status">
            <h2>Stopped</h2>
            <p>ELRS links are looked for while a view runs. Press ▶ Start in the view’s header.</p>
          </div>
        ) : !on24.length ? (
          <div className="card" role="status">
            <h2>ELRS is on 2.4 GHz</h2>
            <p>
              {open.map((v) => `${called(v, true)} is at ${mhz(v.centre, 0)} MHz`).join(', ')}. ELRS links hop over 2400–2480 MHz, so there is
              nothing to find here.
            </p>
            {a && !a.bands.includes('2.4') ? (
              <p>View A’s adapter receives 5 GHz only: it cannot be tuned there.</p>
            ) : (
              spread ?? (!p.fleet && <button onClick={() => p.tune?.(p.extend ? 2422e6 : 2442e6)}>Tune A to {p.extend ? 2422 : 2442} MHz</button>)
            )}
          </div>
        ) : (
          <div className="card" role="status">
            <h2>ELRS needs a span without gaps</h2>
            <p>
              {on24.map((v) => `${called(v, true)} shows ${spanLabel(v.fs)}${v.gapped ? ', gapped' : ''}`).join(', ')}. A packet is longer
              than a slice between two gaps{p.fleet ? '.' : ': pick 40 MHz in the sidebar’s Span list, or 80 MHz on an MT7922.'}
            </p>
            {spread}
          </div>
        )}
        {!p.fleet && (
          <span className="note">
            One adapter at 2442 MHz with a 40 MHz span has 40 of the 80 hop channels. An MT7922 there with an 80 MHz span has 78, as have two adapters
            in Two views › Extend, A 2422 and B 2462 MHz.
          </span>
        )}
      </>
    );

  const lost = !!sel?.lost;
  const tlm = sel?.tlm ?? { other: [] };
  const dim = lost ? ' dim' : '';
  const top = Math.max(1, ...(sel?.hops ?? []));
  const whose = lost ? 'last values' : `${sel?.yours ? 'your link' : mine ? 'not yours' : 'not known to be yours'} · Mode 2, AETR`;
  // the most two adjoining 40 MHz spans or one of 80 MHz have is 78: with fewer in view, the share seen says of which
  const part = !heard.length || covered >= 78 ? '' : ` · ${names} ${heard.length > 1 ? 'have' : 'has'} ${covered === 40 ? 'half the channels' : `${covered} of the 80 channels`}`;
  return (
    <>
      {head}
      <section className="sbgroup">
        <h3>
          ELRS links<small>{links.length ? 'level over the noise · share of packets' : 'none found yet'}</small>
        </h3>
        <table className="found" aria-label="ELRS links found">
          <thead>
            <tr>
              <th scope="col">Link</th>
              <th scope="col">Level</th>
              <th scope="col">Seen</th>
            </tr>
          </thead>
          <tbody>
            {!links.length && (
              <tr>
                <td colSpan={3} className="none">
                  No ELRS link heard yet.
                </td>
              </tr>
            )}
            {links.map((l) => (
              <tr key={l.id} className={l === sel ? 'sel' : undefined}>
                <th scope="row">
                  <button aria-pressed={l === sel} onClick={() => setPick(l.id)}>
                    <span className="swatch" aria-hidden="true" style={{ background: LINK_COLOUR[l.colour % LINK_COLOUR.length] }} />
                    {l.rate} Hz
                    {l.yours && <span className="tag">yours</span>}
                    {l.lost && (heard.length ? <span className="badge">LOST {l.quiet.toFixed(0)} s</span> : <span className="muted">not listening</span>)}
                  </button>
                </th>
                <td>{l.lost || l.txDb === null ? '—' : `${minus(l.txDb)} dB`}</td>
                <td>{l.lost ? '—' : `${l.seen} %`}</td>
              </tr>
            ))}
          </tbody>
        </table>
        <div className="row">
          <label htmlFor={id}>Your binding phrase</label>
          <input id={id} className="phrase" type="text" autoComplete="off" spellCheck={false} placeholder="optional" value={p.phrase}
            aria-describedby={`${id}-note`} onChange={(e) => setPhrase(e.target.value)} />
          {p.phrase && <button onClick={() => setPhrase('')}>Forget</button>}
        </div>
        {p.phrase && links.length > 0 && !mine ? (
          <span id={`${id}-note`} className="note warn">
            No decoded link matches it.
          </span>
        ) : (
          <span id={`${id}-note`} className="note">
            {mine ? `It matches the ${mine.rate} Hz link, marked “yours”.` : p.phrase ? 'It marks your link “yours” once that is found.' : 'Marks your own link “yours” among those found.'}{' '}
            Kept until the app closes; never saved.
          </span>
        )}
      </section>
      {sel ? (
        <>
          {lost &&
            (heard.length ? (
              <div className="lostnote" role="status">
                No packets from this link for {sel.quiet.toFixed(0)} s. Its last values stay, dimmed; it leaves the list after a minute.
              </div>
            ) : (
              // (no view listens for ELRS: the link may well be there)
              <span className="note" role="status">
                {open.length || p.fleet ? `No ${p.fleet ? 'adapter' : 'view'} is listening for ELRS now` : 'Stopped'}: the link was last heard {sel.quiet.toFixed(0)} s ago. Its last values stay,
                dimmed; it leaves the list after a minute.
              </span>
            ))}
          <section className="sbgroup">
            <h3>
              Sticks<small>{whose}</small>
            </h3>
            {sel.sticks ? (
              <div className={`gimbals${dim}`}>
                <Sticks elrs={elrs} id={sel.id} values />
              </div>
            ) : (
              <span className="note">No stick packet from this link yet.</span>
            )}
          </section>
          <section className="sbgroup">
            <h3>
              Switches<small>{lost ? 'last values' : 'channels 6–12'}</small>
            </h3>
            <div className={`row${dim}`}>
              <span className="muted">Channel 5 · arm</span>
              {sel.arm === null ? '–' : <span className={sel.arm ? 'badge' : 'tag'}>{sel.arm ? 'ARMED' : 'disarmed'}</span>}
            </div>
            <div className={`switches${dim}`}>
              {sel.sw.map((w, i) => (
                <div key={i}>
                  <div className="pips" role="img" aria-label={`Channel ${6 + i}: ${w ? w.text : 'not seen yet'}`}>
                    {(['high', 'mid', 'low'] as const).map((q) => (
                      <i key={q} className={w?.pos === q ? 'on' : undefined} />
                    ))}
                  </div>
                  <b>{6 + i}</b>
                  <span>{w ? w.text : '–'}</span>
                </div>
              ))}
            </div>
          </section>
          {(tlm.heard || tlm.battery || tlm.mode !== undefined || tlm.attitude || tlm.other.length > 0) && (
            <section className="sbgroup">
              <h3>
                Telemetry<small>{lost ? 'last values' : 'what the receiver sends back'}</small>
              </h3>
              <dl className={`kv${dim}`}>
                {tlm.heard && (
                  <>
                    <dt>Uplink</dt>
                    <dd title="The transmitter as the receiver hears it">
                      {minus(tlm.heard.dbm)} dBm{tlm.heard.dbm2 !== null && ` / ${minus(tlm.heard.dbm2)}`} · LQ {tlm.heard.lq} % · SNR {minus(tlm.heard.snr)} dB
                      {!tlm.heard.match && ' · model mismatch'}
                    </dd>
                  </>
                )}
                {tlm.battery && (
                  <>
                    <dt>Battery</dt>
                    <dd>
                      {tlm.battery.volts.toFixed(1)} V · {tlm.battery.amps.toFixed(1)} A · {tlm.battery.mah} mAh · {tlm.battery.percent} %
                    </dd>
                  </>
                )}
                {tlm.mode !== undefined && (
                  <>
                    <dt>Flight mode</dt>
                    <dd>{tlm.mode || '–'}</dd>
                  </>
                )}
                {tlm.attitude && (
                  <>
                    <dt>Attitude</dt>
                    <dd>
                      pitch {minus(tlm.attitude.pitch)}° · roll {minus(tlm.attitude.roll)}° · yaw {minus(tlm.attitude.yaw)}°
                    </dd>
                  </>
                )}
                {tlm.other.length > 0 && (
                  <>
                    <dt>Also sent</dt>
                    <dd>{tlm.other.map((t) => CRSF[t] ?? `type 0x${t.toString(16).padStart(2, '0')}`).join(', ')} · not read</dd>
                  </>
                )}
              </dl>
            </section>
          )}
          {!lost && (
            <section className="sbgroup">
              <h3>
                Link<small>dB over the noise</small>
              </h3>
              <dl className="kv">
                <dt>Rate</dt>
                <dd>
                  {sel.rate} Hz · packets {(sel.us / 1000).toFixed(1)} ms
                </dd>
                <dt>Hop</dt>
                <dd>every {sel.hopEvery} packets · 80 channels</dd>
                {sel.txDb !== null && (
                  <>
                    <dt>Transmitter</dt>
                    <dd>{level(sel.txDb)}</dd>
                  </>
                )}
                {sel.rxDb !== null && (
                  <>
                    <dt>Receiver</dt>
                    <dd>{level(sel.rxDb)}</dd>
                  </>
                )}
                {sel.telemetry > 0 && (
                  <>
                    <dt>Telemetry</dt>
                    <dd>1 packet in {Math.round(1 / sel.telemetry)}</dd>
                  </>
                )}
                <dt>Packets seen</dt>
                <dd>
                  {sel.seen} %{part}
                </dd>
                {sel.decoded !== null && (
                  <>
                    <dt>Decoded</dt>
                    <dd>{sel.decoded} % of those seen</dd>
                  </>
                )}
              </dl>
            </section>
          )}
        </>
      ) : (
        <section className="sbgroup">
          <h3>
            Listening<small>{heard.map((v) => `${called(v)} · ${spanLabel(v.fs)} span`).join(', ')}</small>
          </h3>
          <span className="note">
            On {[...new Set(heard.map(edges))].join(' and ')} MHz: {covered} of the 80 hop channels. Switch the transmitter on; its link appears here when the hop
            pattern is recognised.
          </span>
          <span className="note">Decoded: 50 and 250 Hz links of ExpressLRS 3.</span>
        </section>
      )}
      <section className="sbgroup">
        <h3>
          Hops<small>{heard.length > 1 ? `${heard.length === 2 ? 'two' : heard.length} adapters${sameSpan ? ' · the same span' : ''}` : heard.length ? 'one adapter' : ''}</small>
        </h3>
        <div>
          <div className={`hops${dim}`} role="img" aria-label={`Hop channels 2400 to 2480 MHz: ${covered} of 80 inside the adapters’ spans`}>
            {cells.map((inside, k) => {
              const n = sel?.hops[k] ?? 0;
              return <i key={k} className={inside ? 'in' : undefined} style={n ? { background: LINK_COLOUR[sel!.colour % LINK_COLOUR.length], opacity: 0.5 + (0.5 * n) / top } : undefined} />;
            })}
          </div>
          <div className="hopspans">
            {spans.length < 3 && spans.map((v, i) => { // (more would lie on top of each other)
              const on = heard.filter((o) => o.centre === v.centre && o.fs === v.fs).length;
              const x0 = Math.max(0, (lo(v) / 1e6 - 2400) / 80), x1 = Math.min(1, (hi(v) / 1e6 - 2400) / 80);
              return (
                <span key={v.slot} className={`s${p.fleet ? i : v.slot}`} style={{ left: `${100 * x0}%`, width: `${100 * (x1 - x0)}%` }}>
                  {on < 2 ? short(v) : p.fleet ? `${on} adapters` : names} · {edges(v)}
                </span>
              );
            })}
          </div>
          <div className="hopaxis">
            {[2400, 2420, 2440, 2460, 2480].map((f, i) => (
              <span key={f} style={{ left: `${25 * i}%` }}>
                {f}
              </span>
            ))}
          </div>
        </div>
        <span className="note">
          {lost
            ? 'The channels it was last seen on.'
            : !heard.length
              ? `No ${p.fleet ? 'adapter' : 'view'} is listening on 2.4 GHz now.`
              : sameSpan
                ? `${covered} of 80 channels are inside the span ${p.fleet ? 'the adapters share.' : 'both views share (Compare). For the whole band: Two views › Extend, A 2422 and B 2462 MHz.'}`
                : heard.length > 1
                  ? `${covered} of 80 channels are inside the ${heard.length === 2 ? 'two ' : ''}spans: ${heard.map((v) => `${short(v)} ${count(v)}`).join(', ')}.${outside}`
                : `${covered} of 80 channels are inside ${names}’s span${covered === 40 ? ', so half the hops are missed' : ''}.${outside || (p.fleet ? ' A second adapter in the Fleet can take the rest.' : ' A second adapter sees the rest: Two views › Extend, A 2422 and B 2462 MHz.')}`}
        </span>
        {heard.length > 0 && spread}
        {heard.filter((v) => (v.skipped ?? 0) > 1).map((v) => (
          <span key={v.slot} className="note warn">
            {called(v, true)} skips {v.skipped} % of its samples: {v.host ?? 'this PC'} cannot keep up, so it misses packets that were on the air.
          </span>
        ))}
      </section>
    </>
  );
}
