// SPDX-License-Identifier: GPL-2.0-only
// Channel tables for the header and the spectrum markers: the Wi-Fi channels, plus 68-96 between
// UNII-2 and UNII-2e (no Wi-Fi there, but the radio receives and the band ruler has cells for them).
// 6 GHz channel numbers (1, 5, 9, ...) repeat 2.4 GHz ones, so inside the app those channels go by the number
// the 5 GHz formula gives them, 190 higher: 191 is 6 GHz channel 1 (5955 MHz). chName is what is shown.

// A number over 1000 is an analog FPV channel (R1-R8, L1-L8), by its MHz.
import { FPV_BANDS } from './fpv';

export type Band = '2.4' | '5' | '6';
export type Channel = { label: string; ch: number; width: 20 | 40; centre: number; band: Band };
const SIX = 190;
export const bandOfChan = (ch: number): Band => (ch <= 14 ? '2.4' : ch > 1000 ? '5' : ch > SIX ? '6' : '5');
const fpvName = new Map(['R', 'L'].flatMap((b) => FPV_BANDS[b].map((f, i) => [f, `${b}${i + 1}`])));
export const chName = (ch: number) => fpvName.get(ch) ?? `${ch > SIX ? ch - SIX : ch}`;

// a channel's centre frequency (Hz)
export const centre = (ch: number) => (ch > 1000 ? ch : ch <= 14 ? (ch === 14 ? 2484 : 2407 + 5 * ch) : 5000 + 5 * ch) * 1e6;
const mhz = centre;

const five20 = [
  ...[36, 40, 44, 48, 52, 56, 60, 64],
  ...[68, 72, 76, 80, 84, 88, 92, 96],
  ...[100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144],
  ...[149, 153, 157, 161, 165, 169, 173, 177],
];
export const six20 = Array.from({ length: 24 }, (_, i) => SIX + 1 + 4 * i); // 6 GHz 1-93: UNII-5, what the MT7922 hears whole
const five40 = [36, 44, 52, 60, 68, 76, 84, 92, 100, 108, 116, 124, 132, 140, 149, 157, 165, 173];

export const CHANNELS: Channel[] = [
  ...Array.from({ length: 13 }, (_, i) => ({ label: `${i + 1}`, ch: i + 1, width: 20 as const, centre: mhz(i + 1), band: '2.4' as const })),
  ...five20.map((c) => ({ label: `${c}`, ch: c, width: 20 as const, centre: mhz(c), band: '5' as const })),
  ...six20.map((c) => ({ label: chName(c), ch: c, width: 20 as const, centre: mhz(c), band: '6' as const })),
  ...five40.map((c) => ({ label: `${c}+${c + 4}`, ch: c, width: 40 as const, centre: mhz(c) + 10e6, band: '5' as const })),
];

// 20 MHz channels whose centre lies in [lo, hi] (for markers).
export function channelsIn(lo: number, hi: number): Channel[] {
  return CHANNELS.filter((c) => c.width === 20 && c.centre >= lo && c.centre <= hi);
}

// The picker entry for a centre frequency, preferring the given width (a 20 MHz channel can be
// viewed with a 40 MHz span and the other way round).
export function channelAt(freq: number, width: number): Channel | undefined {
  const at = CHANNELS.filter((c) => Math.abs(c.centre - freq) < 1e3);
  return at.find((c) => c.width === width) ?? at[0];
}

