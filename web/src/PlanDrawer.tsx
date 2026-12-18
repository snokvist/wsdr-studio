// SPDX-License-Identifier: GPL-2.0-only
// Fleet's plan settings: one row of channel cells per assignment, laid out as the band ruler lays them
// out, all rows on the same columns (so overlaps line up). The first row's channels are shared out
// between the adapters on split; each further row is an adapter on its own channels (it sweeps all of
// them, or stares on one). Each row is on one band; the cells show the picked row's band. Below: the
// step time and what the hub would do with all this (a dry run of the same planner, planner.h).
// Which adapters split, go on their own or sit out is also set in the Fleet table below.
import { Fragment } from 'react';
import { RANGES, chanRuns, chansOf, type Range } from './bands';
import { centre, chName } from './channels';
import { bandOfChans } from './util';
import { Seg } from './ui';

export type PlanShare = { stream: number; lo: number; hi: number; fs: number; centres: number[]; own: boolean; gapped?: boolean };
// a dry run's answer: every assignment, and how many adapters could share the split
export type PlanPreview = { able: number; assignments: PlanShare[]; error?: string };
// key: '' the split, else the adapter's MAC; sub: what it gives (warn: why it gives nothing)
export type PlanRow = { key: string; label: string; colour?: string; chans: number[]; sub: string; warn?: boolean };
const PERIODS = [150, 300, 500, 1000];

export function PlanDrawer(p: {
  rows: PlanRow[]; // the split first, then each adapter on its own channels
  sel: string; setSel: (key: string) => void; // the row the presets and group headers change
  setChans: (key: string, c: number[]) => void;
  drop: (key: string) => void; // an adapter back to split
  adds: { key: string; label: string; colour: string }[]; add: (key: string) => void; // adapters that can go on their own
  presets: Range[];                // the ranges offered (6 GHz: only with an adapter that hears it)
  splitN: number;                  // adapters on split
  under: (ch: number) => string | undefined; // the colour of the split adapter whose share holds this channel
  period: number; setPeriod: (ms: number) => void;
  why: string | null;              // why it cannot start
  preview: PlanPreview | null;     // null: not known yet
  fleet: number;                   // adapters in the fleet
  running: { version?: number; revisit_s?: number } | null;
  changed: boolean;                // the settings differ from the running plan's
  start: () => void; stop: () => void; revert: () => void; close: () => void;
}) {
  const split = p.rows[0], sel = p.rows.find((r) => r.key === p.sel) ?? split;
  // the band shown: the picked row's (an empty one: the split's; a preset of another band moves it there)
  const band = bandOfChans(sel.chans) ?? bandOfChans(split.chans) ?? '5';
  const toggle = (r: PlanRow, cs: number[]) => {
    const picked = new Set(r.chans), all = cs.every((c) => picked.has(c));
    p.setSel(r.key);
    p.setChans(r.key, all ? r.chans.filter((c) => !cs.includes(c)) : [...new Set([...r.chans, ...cs])].sort((a, b) => a - b));
  };
  const v = p.preview, shared = v?.assignments.filter((a) => !a.own) ?? [], owned = (v?.assignments.length ?? 0) - shared.length;
  const steps = Math.max(0, ...shared.map((a) => a.centres.length)); // (the most any sharing adapter takes)
  const can = !p.why && !!v && !v.error && (shared.length > 0 || owned > 0);
  const revisit = (ms: number) => `${((steps * ms) / 1e3).toFixed(1)} s`; // (every adapter steps at once)
  const what = (() => {
    if (p.why) return p.why;
    if (!v) return 'Planning…';
    if (v.error) return v.error;
    if (!p.fleet) return 'No adapter in the fleet yet: add one below';
    if (!split.chans.length) return 'Nothing shared: only the adapters on their own channels sweep';
    if (!v.able) return p.splitN ? `No adapter on split hears ${bandOfChans(split.chans)} GHz` : 'No adapter left on split: the shared channels are not swept';
    if (!shared.length) return 'The adapters on split cannot cover the shared channels';
    const n = shared.length, idle = v.able > n ? ` · ${v.able - n} idle` : '';
    // (past what these adapters tune: ch 177 with only an MT7922)
    const deaf = split.chans.filter((c) => !shared.some((a) => centre(c) >= a.lo && centre(c) <= a.hi));
    return `Split: ${n} adapter${n > 1 ? 's' : ''} · ${steps} step${steps > 1 ? 's' : ''} each · each MHz revisited every ${revisit(p.period)}${idle}${deaf.length ? ` · ch ${chanRuns(deaf)} not heard` : ''}`;
  })();
  const groups = RANGES[band].groups;
  // the grid's columns: the row's name, then each group's cells (a narrow gap between groups), then ×
  const cols = ['max-content', ...groups.map((g, i) => `${i ? '6px ' : ''}repeat(${g.chans.length}, 24px)`), '28px'].join(' ');
  const span = groups.reduce((n, g, i) => n + g.chans.length + (i ? 1 : 0), 0);
  const presetsFor = `Presets for ${sel.key ? sel.label : 'the split'}`;
  return (
    <section className="plan-drawer" aria-label="Plan">
      <div className="plan-row">
        <span className="muted ctl-lbl plan-presets-for" title={presetsFor}>{presetsFor}</span>
        {p.presets.map((r) => (
          <button key={r} onClick={() => p.setChans(sel.key, chansOf(r))} title={`Pick ${RANGES[r].title}`}>
            {RANGES[r].label}
          </button>
        ))}
        <button onClick={() => p.setChans(sel.key, [])} disabled={!sel.chans.length}>Clear</button>
        <span className="spacer" />
        <button onClick={p.close} title="Close the plan settings (Esc)" aria-label="Close the plan settings">×</button>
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
                title={`${g.out ? 'No Wi-Fi channels: receive only. ' : ''}All of ${g.name || 'the band'} on or off, for ${sel.key ? sel.label : 'the split'}`}>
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
                title={`${r.label}: ${r.sub}. ${r.key ? 'It sweeps these channels on its own' : 'Shared out between the adapters on split'}: click to pick it for the presets`}>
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
                        <button key={c} className={`plan-cell${on ? ' on' : ''}${g.out ? ' out' : ''}`} aria-pressed={on} aria-label={`${r.key ? r.label : 'split'}: channel ${chName(c)}`}
                          style={u ? { boxShadow: `inset 0 -3px ${u}` } : undefined} onClick={() => toggle(r, [c])}>
                          {chName(c)}
                        </button>
                      );
                    })}
                  </Fragment>
                ))
              )}
              {r.key ? (
                <button onClick={() => p.drop(r.key)} title={`${r.label} back to split (it takes a share of the split's channels)`} aria-label={`${r.label} back to split`}>×</button>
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
            <button key={a.key} onClick={() => p.add(a.key)} title={`${a.label} sweeps channels of its own, starting from its share of the split`}>
              + <span className="swatch" style={{ background: a.colour }} />{a.label}
            </button>
          ))}
        </div>
      )}
      <div className="plan-row">
        <span className="muted ctl-lbl">Step → revisit</span>
        <Seg value={String(p.period)} onChange={(x) => p.setPeriod(Number(x))}
          title="How long each adapter listens per step (and, after it, how often every MHz of the split is heard): longer hears more of each channel, shorter comes back sooner"
          options={PERIODS.map((ms) => [String(ms), can && steps ? `${ms} ms → ${revisit(ms)}` : `${ms} ms`])} />
        <span className={can ? 'plan-what' : 'plan-what amber'}>{what}</span>
        <span className="spacer" />
        {p.running ? (
          <>
            {p.changed ? (
              <>
                <span className="amber">changed</span>
                <button className="on" disabled={!can} onClick={p.start} title="Send the changed plan (only adapters whose share changes are retuned)">Apply</button>
                <button onClick={p.revert} title="Back to the running plan's settings">Revert</button>
              </>
            ) : (
              <span className="muted">running v{p.running.version} · every {(p.running.revisit_s ?? 0).toFixed(1)} s</span>
            )}
            <button onClick={p.stop} title="Stop the plan (Space)">■ Stop</button>
          </>
        ) : (
          <button className="on" disabled={!can} onClick={p.start} title="Start the plan (Space)">▶ Start plan</button>
        )}
      </div>
    </section>
  );
}
