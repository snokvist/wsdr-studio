// SPDX-License-Identifier: GPL-2.0-only
// What the Fleet's spectrum sweep covers: one row of channel cells per assignment, laid out as the band ruler lays
// them out, all rows on the same columns (so overlaps line up). The first row's channels are shared out between the
// adapters whose job is Spectrum; each further row is one of them on its own channels (it sweeps all of them, or
// stares on one). Each row is on one band; the cells show the picked row's band. A change takes effect at once.
import { Fragment } from 'react';
import { RANGES, chanRuns, chansOf, type Range } from './bands';
import { chName } from './channels';
import { bandOfChans } from './util';

export type PlanShare = { stream: number; lo: number; hi: number; fs: number; centres: number[]; own: boolean; gapped?: boolean };
// key: '' the shared channels, else the adapter's MAC; sub: what it gives (warn: why it gives nothing)
export type PlanRow = { key: string; label: string; colour?: string; chans: number[]; sub: string; warn?: boolean };
export const PERIODS = [150, 300, 500, 1000];

export function PlanDrawer(p: {
  rows: PlanRow[]; // the shared channels first, then each adapter on its own channels
  sel: string; setSel: (key: string) => void; // the row the presets and group headers change
  setChans: (key: string, c: number[]) => void;
  drop: (key: string) => void; // an adapter back to the shared channels
  adds: { key: string; label: string; colour: string }[]; add: (key: string) => void; // adapters that can go on their own
  presets: Range[];                // the ranges offered (6 GHz: only with an adapter that hears it)
  sharing: number;                 // adapters that share them
  under: (ch: number) => string | undefined; // the colour of the adapter whose share holds this channel
  period: number;
  why: string | null;              // why these channels cannot be swept
  shares: PlanShare[];             // what the adapters were given
  deaf: number[];                  // the shared channels no share hears
  close: () => void;
}) {
  const first = p.rows[0], sel = p.rows.find((r) => r.key === p.sel) ?? first;
  // the band shown: the picked row's (an empty one: the shared ones'; a preset of another band moves it there)
  const band = bandOfChans(sel.chans) ?? bandOfChans(first.chans) ?? '5';
  const toggle = (r: PlanRow, cs: number[]) => {
    const picked = new Set(r.chans), all = cs.every((c) => picked.has(c));
    p.setSel(r.key);
    p.setChans(r.key, all ? r.chans.filter((c) => !cs.includes(c)) : [...new Set([...r.chans, ...cs])].sort((a, b) => a - b));
  };
  const shared = p.shares.filter((a) => !a.own), n = shared.length;
  const steps = Math.max(0, ...shared.map((a) => a.centres.length)); // (the most any sharing adapter takes; every adapter steps at once)
  const what = (() => {
    if (p.why) return p.why;
    if (!first.chans.length) return 'Nothing shared: only the adapters on their own channels sweep';
    if (!p.sharing) return 'No adapter has the job now: these channels are swept when one does';
    if (!n) return `No adapter whose job is Spectrum hears ${bandOfChans(first.chans)} GHz`;
    const idle = p.sharing > n ? ` · ${p.sharing - n} idle` : '';
    return `${n} adapter${n > 1 ? 's' : ''} · ${steps} step${steps > 1 ? 's' : ''} each · each MHz revisited every ${((steps * p.period) / 1e3).toFixed(1)} s${idle}${p.deaf.length ? ` · ch ${chanRuns(p.deaf)} not heard` : ''}`;
  })();
  const groups = RANGES[band].groups;
  // the grid's columns: the row's name, then each group's cells (a narrow gap between groups), then ×
  const cols = ['max-content', ...groups.map((g, i) => `${i ? '6px ' : ''}repeat(${g.chans.length}, 24px)`), '28px'].join(' ');
  const span = groups.reduce((n, g, i) => n + g.chans.length + (i ? 1 : 0), 0);
  const presetsFor = `Presets for ${sel.key ? sel.label : 'the shared channels'}`;
  return (
    <section className="plan-drawer" aria-label="Spectrum sweep">
      <div className="plan-row">
        <span className="muted ctl-lbl plan-presets-for" title={presetsFor}>{presetsFor}</span>
        {p.presets.map((r) => (
          <button key={r} onClick={() => p.setChans(sel.key, chansOf(r))} title={`Pick ${RANGES[r].title}`}>
            {RANGES[r].label}
          </button>
        ))}
        <button onClick={() => p.setChans(sel.key, [])} disabled={!sel.chans.length}>Clear</button>
        <span className="spacer" />
        <button onClick={p.close} title="Close the sweep’s channels (Esc)" aria-label="Close the sweep’s channels">×</button>
      </div>
      <div className="plan-grid" style={{ gridTemplateColumns: cols }}>
        <span className="muted plan-band-name">{band} GHz</span>
        {groups.map((g, i) => {
          const n = g.chans.filter((c) => sel.chans.includes(c)).length;
          return (
            <Fragment key={g.name || band}>
              {i > 0 && <span />}
              <button className={`plan-ghead${n && n < g.chans.length ? ' some' : ''}${g.out ? ' out' : ''}`} style={{ gridColumn: `span ${g.chans.length}` }}
                onClick={() => toggle(sel, g.chans)} aria-pressed={n === g.chans.length ? true : n ? 'mixed' : false}
                title={`${g.out ? 'No Wi-Fi channels: receive only. ' : ''}All of ${g.name || 'the band'} on or off, for ${sel.key ? sel.label : 'the shared channels'}`}>
                {g.name || 'Channels'}
              </button>
            </Fragment>
          );
        })}
        <span />
        {p.rows.map((r) => {
          const elsewhere = r.chans.length > 0 && bandOfChans(r.chans) !== band, where = `ch ${chanRuns(r.chans)} (${bandOfChans(r.chans)} GHz)`;
          return (
            <Fragment key={r.key}>
              <button className={r.key === sel.key ? 'plan-rowname on' : 'plan-rowname'} aria-pressed={r.key === sel.key} onClick={() => p.setSel(r.key)}
                title={`${r.label}: ${r.sub}. ${r.key ? 'It sweeps these channels on its own' : 'Shared out between the adapters whose job is Spectrum'}: click to pick it for the presets`}>
                <span>{r.colour && <span className="swatch" style={{ background: r.colour }} />}{r.label}</span>
                <small className={r.warn ? 'amber' : 'muted'}>{r.sub}</small>
              </button>
              {elsewhere ? (
                <span className="muted plan-elsewhere" style={{ gridColumn: `span ${span}` }} title={where}>{where}: pick the row to change them</span>
              ) : (
                groups.map((g, i) => (
                  <Fragment key={g.name || band}>
                    {i > 0 && <span />}
                    {g.chans.map((c) => {
                      const on = r.chans.includes(c), u = !r.key && on ? p.under(c) : undefined;
                      return (
                        <button key={c} className={`plan-cell${on ? ' on' : ''}${g.out ? ' out' : ''}`} aria-pressed={on} aria-label={`${r.key ? r.label : 'shared'}: channel ${chName(c)}`}
                          style={u ? { boxShadow: `inset 0 -3px ${u}` } : undefined} onClick={() => toggle(r, [c])}>
                          {chName(c)}
                        </button>
                      );
                    })}
                  </Fragment>
                ))
              )}
              {r.key ? (
                <button onClick={() => p.drop(r.key)} title={`${r.label} back to the shared channels`} aria-label={`${r.label} back to the shared channels`}>×</button>
              ) : (
                <span />
              )}
            </Fragment>
          );
        })}
      </div>
      {p.adds.length > 0 && (
        <div className="plan-row">
          <span className="muted ctl-lbl">Own channels for</span>
          {p.adds.map((a) => (
            <button key={a.key} onClick={() => p.add(a.key)} title={`${a.label} sweeps channels of its own, starting from its share`}>
              + <span className="swatch" style={{ background: a.colour }} />{a.label}
            </button>
          ))}
        </div>
      )}
      <div className="plan-row">
        <span className={p.why || !n ? 'plan-what amber' : 'plan-what'}>{what}</span>
      </div>
    </section>
  );
}
