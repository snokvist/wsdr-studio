// SPDX-License-Identifier: GPL-2.0-only
// One socket for the window, shared by both views. Rows and events tagged with a slot go to that
// view (rows also reach the other view, for its overlay); untagged events go to everyone. The latest
// state events are kept, so a view that appears later (entering a two-adapter mode) starts current.
import { Client, PROTOCOL, type Row } from './protocol';
import type { TapFrame } from './taps/index';

/* eslint-disable @typescript-eslint/no-explicit-any */
export type Sub = {
  slot: number | null;            // null: every event (the app shell); no rows
  row?: (r: Row) => void;         // this slot's rows
  other?: (r: Row) => void;       // the other slot's rows
  all?: (r: Row) => void;         // every row (the stitched Panorama plot)
  steps?: (r: Row) => void;       // every sweep step's held row, any stream (Row.stepRow; they reach no other callback)
  any?: (r: Row) => void;         // every live row of every stream, here and on a hub's nodes (the Fleet view)
  tap?: (f: TapFrame) => void;    // this slot's tap frames (taps/index.ts)
  event?: (e: any) => void;
  connection?: (up: boolean) => void;
  giveUp?: (why: string) => void;
};

export const VIEWS = 2; // streams 0 and 1 are views A and B; 2 and up are the fleet's (this PC's, then the nodes')
const KEPT = new Set(['hello', 'devices', 'caps', 'settings', 'status', 'tap', 'node', 'plan', 'pairing']); // node: a hub's nodes (one each)

export class Hub {
  private client: Client | null = null;
  private subs = new Set<Sub>();
  private kept = new Map<string, any>(); // `${slot}:${type}` (a tap's: `:${kind}` added) -> the latest event
  private gen = 0;
  private up = false;
  private fatal: string | null = null;

  private make: () => Promise<Client>; // the socket: the app's (its token), or the overview's (Client.viewer)

  constructor(make: () => Promise<Client> = Client.fromLocation) {
    this.make = make;
  }

  start() {
    const gen = ++this.gen;
    this.make()
      .then((c) => {
        if (gen !== this.gen) return; // stopped meanwhile
        this.client = c;
        c.onRow = (r) => {
          if (gen !== this.gen) return; // a stopped client's late callbacks
          for (const s of this.subs) {
            if (r.stepRow) {
              s.steps?.(r);
              continue;
            }
            s.any?.(r);
            if (r.slot >= VIEWS) continue; // a stream past the app's views A and B (a script's): not theirs
            s.all?.(r);
            if (s.slot === r.slot) s.row?.(r);
            else if (s.slot !== null) s.other?.(r);
          }
        };
        c.onTap = (f) => {
          if (gen !== this.gen) return;
          for (const s of this.subs) if (s.slot === f.slot) s.tap?.(f);
        };
        c.onConnection = (up) => {
          if (gen !== this.gen) return;
          this.up = up;
          if (!up) this.kept.clear(); // the server sends the state again on reconnect
          for (const s of this.subs) s.connection?.(up);
        };
        c.onGiveUp = (why) => gen === this.gen && this.giveUp(why);
        c.onEvent = (e) => {
          if (gen !== this.gen) return;
          if (e.type === 'hello' && e.version !== PROTOCOL) {
            this.giveUp(`the backend speaks protocol ${e.version}, this page ${PROTOCOL}: restart the app`);
            return;
          }
          // a closed adapter has no live settings: the last run's must not come back to a late view
          if (e.type === 'caps' && !e.open) {
            const k = `${e.slot ?? '-'}:settings`, kept = this.kept.get(k);
            if (kept?.rx) {
              const rest = { ...kept };
              delete rest.rx;
              this.kept.set(k, rest);
            }
          }
          if (KEPT.has(e.type)) {
            const k = `${e.slot ?? '-'}:${e.type}${e.type === 'tap' ? `:${e.kind}` : e.type === 'node' ? `:${e.node}` : ''}`; // (one per tap kind, per node)
            // settings may carry rx or dsp alone: keep both
            this.kept.set(k, e.type === 'settings' ? { ...this.kept.get(k), ...e } : e);
          }
          for (const s of this.subs) if (s.slot === null || e.slot === undefined || e.slot === s.slot) s.event?.(e);
        };
        c.connect();
      })
      .catch((e: Error) => gen === this.gen && this.giveUp(e.message));
  }

  stop() {
    this.gen++;
    this.client?.close();
    this.client = null;
    this.up = false;
    this.kept.clear();
  }

  private giveUp(why: string) {
    this.fatal = why;
    for (const s of this.subs) s.giveUp?.(why);
  }

  // Returns the unsubscribe function. The connection state and the kept events are replayed first.
  subscribe(s: Sub): () => void {
    this.subs.add(s);
    if (this.fatal) s.giveUp?.(this.fatal);
    if (this.up) s.connection?.(true);
    for (const type of KEPT)
      for (const e of this.kept.values())
        if (e.type === type && (s.slot === null || e.slot === undefined || e.slot === s.slot)) s.event?.(e);
    return () => this.subs.delete(s);
  }

  request(cmd: string, args: Record<string, unknown> = {}): Promise<any> {
    return this.client ? this.client.request(cmd, args) : Promise.reject(new Error('not connected'));
  }
}
