// SPDX-License-Identifier: GPL-2.0-only
// The overview's places (Overview.tsx): where everything is, from the window's size alone. Nothing that is heard,
// joins or leaves moves them. All in whole px, as multiples of one unit u (16 px at 1280x800, 21 at 1920x1080).

export const ADAPTERS = 6, LINKS = 3; // places for adapters (a lane and a line each) and for ELRS links
export const LANES = ADAPTERS + 2; // all, the difference, the adapters
const MAX_W = 1920, MAX_H = 1080, MIN_W = 1280, MIN_H = 700; // a larger window: centred; a smaller one scrolls
const clamp = (v: number, a: number, b: number) => Math.min(b, Math.max(a, v));

export type Box = { x: number; y: number; w: number; h: number };
export function layoutOf(winW: number, winH: number) {
  const W = clamp(Math.floor(winW), MIN_W, MAX_W), H = clamp(Math.floor(winH), MIN_H, MAX_H);
  const u = clamp(Math.floor(Math.min(W / 80, H / 50)), 16, 21), r = (k: number) => Math.round(k * u);
  const box = (x: number, y: number, w: number, h: number): Box => ({ x, y, w, h });
  // the plots: a gutter for the levels on their left, a column for the links and the lanes' names on their right
  const px = u + r(3.25), col = r(10.5), pw = W - px - col - 2 * u, cx = px + pw + u;
  const gap = r(0.75), lane = r(1.25), head = 3 * u, sy = head + r(1.25), axis = r(1.5);
  const rest = H - sy - 2 * gap - LANES * lane - axis - gap, sh = Math.floor((rest * 2) / 5), wh = rest - sh;
  const wy = sy + sh + gap, ly = wy + wh + gap, ay = ly + LANES * lane;
  const hy = r(0.75), hh = r(1.5), sx = px + r(7.25), rx = px + pw - 4 * u, slot = r(17.25), gim = Math.floor((col - r(0.5)) / 2);
  const ry = ay + r(0.4), rh = r(1.2), sw = 7 * u, bx = [rx - u - 2 * slot, rx - u - slot]; // the switches: 2.4 GHz, 5 and 6 GHz
  return {
    W, H, u, small: r(0.875), big: r(1.375), lane, gap, gim, cut: r(0.6), edge: r(0.3),
    app: box(px, hy, r(7), hh), dot: box(sx, hy, hh, hh), status: box(sx + r(1.75), hy, r(13.25), hh),
    bands: bx.map((x) => box(x, hy, sw, hh)), busy: bx.map((x) => box(x + sw + r(0.5), hy, slot - sw - r(0.5), hh)),
    reset: box(rx, hy, 4 * u, hh), clock: box(cx, hy, col, hh),
    chans: box(px, head - 2, pw, r(0.95)), mhz: box(px, ry, pw, rh), unit: box(u, ry, r(2.55), rh),
    at: [box(cx, ry, r(3.25), rh), box(cx + r(3.5), ry, r(3), rh), box(cx + col - r(3.75), ry, r(3.75), rh)], // the pointer's MHz, channel, time
    levels: box(u, sy, r(2.55), sh), times: box(r(0.75), wy, r(2.8), wh),
    spec: box(px, sy, pw, sh), wf: box(px, wy, pw, wh), lanes: box(px, ly, pw, LANES * lane), names: box(cx, ly, col, LANES * lane),
    links: Array.from({ length: LINKS }, (_, i) => box(cx, sy + i * Math.floor((wy + wh - sy) / LINKS), col, gim + r(3.75))),
    more: box(cx, head - 2, col, r(0.95)),
  };
}
export type Layout = ReturnType<typeof layoutOf>;

// Who has which place (null: free): each keeps its own while it is in ids, a new one takes the first that is free.
export function takePlaces(places: (number | null)[], ids: number[]): (number | null)[] {
  const out = places.map((p) => (p !== null && ids.includes(p) ? p : null));
  for (const id of ids) {
    const i = out.indexOf(null);
    if (i < 0) break;
    if (!out.includes(id)) out[i] = id;
  }
  return out;
}
