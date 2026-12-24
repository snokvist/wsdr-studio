// fpvDROID decoder: one line of video into a row of pixels. See line_draw.h.
#include "line_draw.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "pixels.h"
#include "vec.h"

namespace kp {

LineDrawer::LineDrawer(int width, double fs, const FilterColour &filter) : _w(width), _fs(fs), _filter(filter) {}

void LineDrawer::set_std(const VideoStd &s) {
  _a0 = s.window.start_us * 1e-6 * _fs;
  _aw = s.window.width_us * 1e-6 * _fs;
  _pal = &s == &kPal;
  // The draw loops take four pixels at a time and may start anywhere (draw), so their last four can reach up
  // to kPad pixels past the row's end: everything they read per pixel has that many more entries, which are
  // worked out like the others and never stored.
  _prev_u.assign(_w + kPad, 0.f);
  _prev_v.assign(_w + kPad, 0.f);
  const size_t cells = static_cast<size_t>(_w / kCalmStep + 2);  // (and one past the last, for the sums)
  _sum_u.assign(cells, 0.f);
  _sum_v.assign(cells, 0.f);
  _calm_u.assign(cells, 0.f);
  _calm_v.assign(cells, 0.f);
  _drawn = {};
  _px_off.resize(_w + kPad);
  for (int x = 0; x < _w + kPad; x++) _px_off[x] = _aw * x / _w;
  constexpr int kStretch = FilterColour::kStretch;
  static_assert(kStretch % 4 == 0);
  _sized.assign(static_cast<size_t>(_w / 4 + kStretch / 4 + 1), 1.f);
  for (int q = 0; q < kSizedTaps; q++)
    _sized_at[q] = static_cast<int>(std::lround(_aw * kStretch / _w * (2 * q + 1) / (2 * kSizedTaps)));
}

// Without colour: each pixel the luma between the two samples either side, then to bytes. The interpolation and
// the conversion go four pixels at a time as vectors; the samples are fetched one by one (there is no gather).
void LineDrawer::draw_grey(uint32_t *row, const SampleRings &R, double base, Brightness br, int x0, int x1) {
  const double *xo = _px_off.data();
  const float *lr = R.luma.data();
  const size_t mask = R.mask;
  const float sg = br.sign, sb = br.black, yscale = br.scale;
  // pixels x .. x + 3; the last four may reach past x1: the first cnt are stored
  for (int x = x0; x < x1; x += 4) {
    const int cnt = std::min(4, x1 - x);
    v4f a, b, f;
    for (int q = 0; q < 4; q++) {
      const double p = base + xo[x + q];
      const int64_t i0 = static_cast<int64_t>(p);
      f[q] = static_cast<float>(p - i0);
      a[q] = lr[i0 & mask];
      b[q] = lr[(i0 + 1) & mask];
    }
    const v4u px = grey_px(sg * (a + (b - a) * f - sb) * yscale);
    store_lanes(row + x, px, cnt);
  }
}

// In colour: as draw_grey. Chroma is interpolated like luma, turned onto the burst's phase and scaled (behind the
// channel filter: sized for its stretch of the line too), PAL-D averaged with the row above, and converted to RGB.
void LineDrawer::draw_colour(uint32_t *row, const SampleRings &R, double base, Brightness br,
                             std::complex<float> rot, float k_uv, const float *sized, bool pal_v, float above, int x0,
                             int x1, double cdel) {
  using cf = std::complex<float>;
  const bool pal = _pal;
  const double *xo = _px_off.data();
  const float *lr = R.luma.data();
  const cf *chr = R.chroma.data();
  const size_t mask = R.mask;
  float *pu = _prev_u.data(), *pv = _prev_v.data();
  const float sg = br.sign, sb = br.black, yscale = br.scale, rr = rot.real(), ri = rot.imag();
  // PAL-D keeps each pixel's U/V for the next line, all four of a group at a time: what the last group puts
  // past x1 is not this line's, and the entries there are put back afterwards.
  float after_u[kPad], after_v[kPad];
  if (pal) {
    std::memcpy(after_u, pu + x1, sizeof after_u);
    std::memcpy(after_v, pv + x1, sizeof after_v);
  }
  // pixels x .. x + 3; the last four may reach past x1: the first cnt are stored. The loop is compiled once with
  // the sizes and once without (null), so that the one without is the loop it was: as fast (one loop with the
  // question asked inside it was 3 % slower with clang), and the same arithmetic (fast-math folds a k_uv that does
  // not change along the line into the turn, which one loop for both cannot: the phone's pictures came out other
  // in the last bits).
  const auto pixels = [&](const float *const sized) __attribute__((always_inline)) {
    for (int x = x0; x < x1; x += 4) {
      const int cnt = std::min(4, x1 - x);
      v4f a, b, f, c0r, c0i, c1r, c1i, fc;
      for (int q = 0; q < 4; q++) {
        const double at = base + xo[x + q];
        const int64_t i0 = static_cast<int64_t>(at);
        f[q] = static_cast<float>(at - i0);
        a[q] = lr[i0 & mask];
        b[q] = lr[(i0 + 1) & mask];
        const double pc = at + cdel;
        const int64_t j0 = static_cast<int64_t>(pc);
        fc[q] = static_cast<float>(pc - j0);
        const cf c0 = chr[j0 & mask], c1 = chr[(j0 + 1) & mask];
        c0r[q] = c0.real();
        c0i[q] = c0.imag();
        c1r[q] = c1.real();
        c1i[q] = c1.imag();
      }
      const v4f y = sg * (a + (b - a) * f - sb) * yscale;
      const v4f cre = c0r + (c1r - c0r) * fc, cim = c0i + (c1i - c0i) * fc;
      const float k = sized ? k_uv * sized[x / 4] : k_uv;
      v4f u = -((cre * rr - cim * ri) * k), v = -((cre * ri + cim * rr) * k);
      if (pal) {
        if (pal_v) v = -v;
        const v4f lu = load4(pu + x), lv = load4(pv + x);  // the row above
        store4(pu + x, u);
        store4(pv + x, v);
        u += above * (lu - u);
        v += above * (lv - v);
      }
      const v4u px = yuv_px(y, u, v);
      store_lanes(row + x, px, cnt);
    }
  };
  if (sized) pixels(sized);
  else pixels(nullptr);
  if (pal) {
    std::memcpy(pu + x1, after_u, sizeof after_u);
    std::memcpy(pv + x1, after_v, sizeof after_v);
  }
}

// A noisy signal's colour (LineColour::calm). Its coloured snow is as fine as the chroma filter lets it be, a
// megahertz and more across, and another on every line; the picture's colours change slowly both ways. So U and V
// are taken at every kCalmStep-th pixel only (a cell: far finer than the smoothing), each cell's are the mean over
// calm.cells cells either side, and of that only the share calm.share is this line's: the rest is what the lines
// above it in the field had there (_calm_u, _calm_v, a cell each). Luma as ever, every pixel. Behind the channel
// filter the cells are sized for the stretch of the line they are drawn on after all that: what is kept of them for
// the lines below is as the filter left it.
void LineDrawer::draw_colour_calm(uint32_t *row, const SampleRings &R, double base, Brightness br,
                                  std::complex<float> rot, float k_uv, const float *sized, Calm calm, bool pal_v,
                                  int x0, int x1, double cdel) {
  using cf = std::complex<float>;
  if (x1 <= x0) return;
  const double *xo = _px_off.data();
  const float *lr = R.luma.data();
  const cf *chr = R.chroma.data();
  const size_t mask = R.mask;
  const float rr = rot.real() * k_uv, ri = rot.imag() * k_uv, vr = pal_v ? -ri : ri, vi = pal_v ? -rr : rr;
  // the cells the pixels [x0, x1) lie in, [g0, g1]; this line's U and V summed from g0 up to each
  const int g0 = x0 / kCalmStep, g1 = (x1 - 1) / kCalmStep;
  float *su = _sum_u.data(), *sv = _sum_v.data();
  float au = 0, av = 0;
  for (int g = g0; g <= g1; g++) {
    su[g - g0] = au;
    sv[g - g0] = av;
    const double pc = base + xo[g * kCalmStep + kCalmStep / 2] + cdel;
    const int64_t j0 = static_cast<int64_t>(pc);
    const float fc = static_cast<float>(pc - j0);
    const cf c0 = chr[j0 & mask], c = c0 + (chr[(j0 + 1) & mask] - c0) * fc;
    au -= c.real() * rr - c.imag() * ri;
    av -= c.real() * vr + c.imag() * vi;
  }
  su[g1 + 1 - g0] = au;
  sv[g1 + 1 - g0] = av;
  float *pu = _calm_u.data(), *pv = _calm_v.data();
  for (int g = g0; g <= g1; g++) {
    const int a = std::max(g0, g - calm.cells), b = std::min(g1 + 1, g + calm.cells + 1);
    const float inv = 1.f / static_cast<float>(b - a);
    pu[g] += calm.share * ((su[b - g0] - su[a - g0]) * inv - pu[g]);
    pv[g] += calm.share * ((sv[b - g0] - sv[a - g0]) * inv - pv[g]);
  }
  // what is drawn: the cells [g0, g1] as they are, or sized (into the sums' arrays, which are done with)
  const float *du = pu + g0, *dv = pv + g0;
  if (sized) {
    static_assert(kCalmStep == 4);  // (a cell is one entry of the sizes)
    const float *__restrict in_u = pu + g0, *__restrict in_v = pv + g0, *__restrict by = sized + g0;
    float *__restrict out_u = su, *__restrict out_v = sv;
    for (int g = 0; g <= g1 - g0; g++) {
      out_u[g] = in_u[g] * by[g];
      out_v[g] = in_v[g] * by[g];
    }
    du = su;
    dv = sv;
  }
  const float sg = br.sign, sb = br.black, yscale = br.scale;
  for (int x = x0; x < x1; x += 4) {
    const int cnt = std::min(4, x1 - x);
    v4f a, b, f, u, v;
    for (int q = 0; q < 4; q++) {
      const double at = base + xo[x + q];
      const int64_t i0 = static_cast<int64_t>(at);
      f[q] = static_cast<float>(at - i0);
      a[q] = lr[i0 & mask];
      b[q] = lr[(i0 + 1) & mask];
      const int g = std::min((x + q) / kCalmStep, g1) - g0;
      u[q] = du[g];
      v[q] = dv[g];
    }
    const v4f y = sg * (a + (b - a) * f - sb) * yscale;
    const v4u px = yuv_px(y, u, v);
    store_lanes(row + x, px, cnt);
  }
}

// Behind the channel filter: what the colour of each stretch of [x0, x1) is to be multiplied by, on top of what the
// burst's size says (k_uv), as filter_colour.h has it. Of the burst the filter let through what it lets through of
// a colour at blanking; of the stretch's colour, what it lets through at the stretch's brightness (the mean of
// kSizedTaps samples across it: a noisy signal's brightness is steadier so). An entry for every four pixels, as
// the draw loops take them.
const float *LineDrawer::size_by_brightness(const SampleRings &R, double base, int x0, int x1, float blank) {
  constexpr int kStretch = FilterColour::kStretch;
  const float k = 1 / _filter.gain(blank);
  const float *lr = R.luma.data();
  const double *xo = _px_off.data();
  for (int c = x0 / kStretch; c <= (x1 - 1) / kStretch; c++) {
    const int64_t i = static_cast<int64_t>(base + xo[std::min(c * kStretch, _w - 1)]);
    float y = 0;
    for (int q = 0; q < kSizedTaps; q++) y += lr[(i + _sized_at[q]) & R.mask];
    const float size = k * _filter.gain(y * (1.f / kSizedTaps));
    for (int g = 0; g < kStretch / 4; g++) _sized[c * (kStretch / 4) + g] = size;
  }
  return _sized.data();
}

void LineDrawer::draw(uint32_t *row, const SampleRings &R, const LineInfo &l, double cdel, BlackWhite bw) {
  // brightness from the picture's black point, scaled to 1 at its white point
  const Brightness br{l.scale.sign, l.scale.at(bw.black), bw.gain() / l.scale.span};
  // chroma -> U/V in luma units: the burst is 0.15/0.7 (PAL; NTSC 20/92.5) of black-to-white, and demodulated
  // chroma comes out as -(U + jV)/2 against a burst of +1/2 (see fpv_sim.py's composite()). Not by the gain: the
  // colour stays as the signal has it (picture_levels.h)
  const LineColour &c = l.colour;
  const float k_uv = 0.215f / std::max(c.size, 1e-6f);
  const std::complex<float> rot = std::polar(1.f, static_cast<float>(-c.phase));
  // [x0, x1): the pixels whose samples are in the rings (a pixel's first sample only grows with x). The others,
  // a run at either end of the line, are black.
  const double base = l.ls + _a0;
  const auto first = [&](int x) { return static_cast<int64_t>(base + _px_off[x]); };
  int x0 = 0, x1 = _w;
  while (x0 < _w && !R.kept(first(x0), 8)) row[x0++] = 0xff000000u;
  while (x1 > x0 && !R.written(first(x1 - 1) + 8)) row[--x1] = 0xff000000u;
  const float *sized = c.on && _filter.on() && x1 > x0 ? size_by_brightness(R, base, x0, x1, l.scale.at(0)) : nullptr;
  // (what runs on from the row above, if that is the row drawn last: calm colour if its colour was drawn calm too,
  // PAL-D's mean if it was drawn as it comes)
  const bool calm = c.on && c.calm.share > 0, above = _drawn.above(l.field, l.k);
  const bool runs_on = above && _drawn.calm, colour_above = above && _drawn.colour && !_drawn.calm;
  _drawn = {l.field, l.k, c.on, calm};
  if (calm) {
    // (PAL: with as much of the row above as PAL-D has, for the errors of hue that the two have opposite ways)
    const float share = runs_on ? std::min(c.calm.share, _pal ? 0.5f : 1.f) : 1.f;
    draw_colour_calm(row, R, base, br, rot, k_uv, sized, {share, c.calm.cells}, c.v_switched, x0, x1, cdel);
  } else if (c.on) {
    draw_colour(row, R, base, br, rot, k_uv, sized, c.v_switched, colour_above ? 0.5f : 0.f, x0, x1, cdel);
  } else {
    draw_grey(row, R, base, br, x0, x1);
  }
}

}  // namespace kp
