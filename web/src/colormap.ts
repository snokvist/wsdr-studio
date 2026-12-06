// SPDX-License-Identifier: GPL-2.0-only
// Turbo colormap (Google, Apache-2.0 polynomial approximation) as a 256-entry RGBA LUT.

function turbo(x: number): [number, number, number] {
  x = Math.min(1, Math.max(0, x));
  const r = 0.13572138 + x * (4.6153926 + x * (-42.66032258 + x * (132.13108234 + x * (-152.94239396 + x * 59.28637943))));
  const g = 0.09140261 + x * (2.19418839 + x * (4.84296658 + x * (-14.18503333 + x * (4.27729857 + x * 2.82956604))));
  const b = 0.1066733 + x * (12.64194608 + x * (-60.58204836 + x * (110.36276771 + x * (-89.90310912 + x * 27.34824973))));
  const c = (v: number) => Math.round(255 * Math.min(1, Math.max(0, v)));
  return [c(r), c(g), c(b)];
}

export const TURBO: Uint32Array = (() => {
  const lut = new Uint32Array(256);
  for (let i = 0; i < 256; i++) {
    const [r, g, b] = turbo(i / 255);
    lut[i] = (255 << 24) | (b << 16) | (g << 8) | r; // little-endian RGBA for ImageData
  }
  return lut;
})();

// A dB value on a scale lo..hi as the views colour it: the floor a dark blue (index 30), not black, so
// "quiet" stays visible and only what is well under the floor fades to black (display.ts' colour()).
export const heatPx = (v: number, lo: number, hi: number) =>
  TURBO[Math.max(0, Math.min(255, Math.round(30 + ((v - lo) * 225) / Math.max(1, hi - lo))))];

// A lane's colour faded by its age (the Fleet view's and the overview's lanes): newest at full colour,
// at the window's end a fifth.
export function fadePx(p: number, age: number, win: number) {
  const f = Math.max(0.2, 1 - (0.8 * age) / win);
  return (0xff << 24) | (Math.round(((p >> 16) & 0xff) * f) << 16) | (Math.round(((p >> 8) & 0xff) * f) << 8) | Math.round((p & 0xff) * f);
}

// The difference lane's colour for A − B (dB): A above red, below blue, equal white; ±12 dB full colour.
export function diffPx(d: number) {
  const t = Math.max(-1, Math.min(1, d / 12));
  const r = t > 0 ? 255 : Math.round(255 * (1 + t)), b = t < 0 ? 255 : Math.round(255 * (1 - t)), g = Math.round(255 * (1 - Math.abs(t)));
  return (0xff << 24) | (b << 16) | (g << 8) | r;
}
