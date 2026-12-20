// SPDX-License-Identifier: GPL-2.0-only
// Look for (the top bar's switch): what the backend searches a view's samples for (the "dsp" command's
// "look"), a family at a time or all of them. Each family marks what it finds on the waterfall (display.ts);
// one may add a panel, docked at the right of the plots, for what it found (ELRS: its links). A new family
// adds its row here, and its marks and events where ELRS has them.
import type { ComponentType, ReactNode } from 'react';
import type { Band } from '../channels';
import type { Look } from '../protocol';
import type { Mode } from '../util';
import type { JobState } from '../fleetjobs';
import type { ElrsStore } from './elrs';
import { ElrsPanel } from './ElrsPanel';

// A view as a panel knows it: where its span is centred (Hz), the span, whether it runs, whether the span is a
// gapped one, and the bands its adapter receives. A Fleet adapter's also: its stream, its name, its host's, whether it
// sweeps, and the % of its samples its host had no time for.
export type LookView = {
  slot: number; centre: number; fs: number; open: boolean; gapped: boolean; bands: Band[];
  stream?: number; name?: string; host?: string; sweeping?: boolean; skipped?: number;
};

// What the Fleet's panel needs to know of its adapters (BandView knows them): those on ELRS, what each switch got,
// whether there are adapters for either, not for both, and the highest frequency one can show a picture of (Hz; 0: none can).
export type Listen = { views: LookView[]; elrs: JobState; analog: JobState; either: boolean; top: number };

// What a family's panel gets: the views shown (A; A and B in the two-view modes), whether they are Extend's
// (B continues where A ends), and a way to retune view A. ELRS's own: its links' store, and the user's
// binding phrase, which App keeps (in memory only) so that it outlives the panel.
export type LookPanelProps = {
  views: LookView[];
  extend?: boolean;
  fleet?: boolean; // views are the Fleet's adapters on ELRS, not views A and B; its panel (FleetPanel.tsx) has the head
  children?: ReactNode; // ... and puts its analog part under the links
  tune?: (hz: number) => void;
  elrs: ElrsStore;
  phrase: string;
  setPhrase: (phrase: string) => void;
};

export const LOOKS: { id: Look; label: string; title: string; Panel?: ComponentType<LookPanelProps> }[] = [
  { id: 'off', label: 'Off', title: 'Nothing is looked for' },
  {
    id: 'all', label: 'All',
    title: 'Wi-Fi frames (802.11a/g/n/ac, and 802.11b at 2.4 GHz) and other signals (Bluetooth, other narrowband bursts, a microwave oven, analog video such as an FPV camera), each marked on the waterfall; hover the waterfall for what they were',
  },
  { id: 'wifi', label: 'Wi-Fi', title: 'Wi-Fi frames only, marked by their format; click a mark for its constellation' },
  { id: 'analog', label: 'Analog', title: 'Analog video only (FM, as an analog FPV camera sends it); click a mark for its picture' },
  {
    id: 'elrs', label: 'ELRS',
    title: 'ExpressLRS radio control links on 2.4 GHz (50 and 250 Hz links of ExpressLRS 3): their packets marked, their sticks and switches in a panel',
    Panel: ElrsPanel,
  },
];

// What is looked for in a mode: in Single and Compare what the switch says; in Extend ELRS only (its stitched
// picture marks nothing else); in the Sweep nothing. (The Fleet has switches of its own: FleetPanel.tsx.)
export const lookIn = (mode: Mode, look: Look): Look =>
  mode === 'map' || mode === 'band' || (mode === 'panorama' && look !== 'elrs') ? 'off' : look;
