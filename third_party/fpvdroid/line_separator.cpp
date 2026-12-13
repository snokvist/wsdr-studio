// fpvDROID decoder: a colour separator that works on whole lines. See line_separator.h.
//
// The passes over a line are written out four samples at a time (v4f: NEON on a phone, SSE on a PC): every one of
// them is a plain sum of products with nothing carried from one sample to the next, which is what the per-sample
// chains of picture_filters.cpp cannot be.
#include "line_separator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstring>

#include "pixels.h"
#include "vec.h"

namespace kp {

namespace {

// Two doubles at a time, and two 64-bit integers (onto_grid).
typedef double v2d __attribute__((vector_size(16)));
typedef int64_t v2l __attribute__((vector_size(16)));

inline v4f vmin(v4f a, v4f b) { return a < b ? a : b; }
inline v4f vmax(v4f a, v4f b) { return a > b ? a : b; }
inline v4f vabs(v4f a) { return vmax(a, -a); }

double bessel_i0(double x) {
  double s = 1, t = 1;
  for (int k = 1; k < 60; k++) {
    t *= (x / (2 * k)) * (x / (2 * k));
    s += t;
    if (t < 1e-14 * s) break;
  }
  return s;
}

double sinc(double x) { return x == 0 ? 1.0 : std::sin(M_PI * x) / (M_PI * x); }

// A tap of a Kaiser-windowed sinc low-pass, -6 dB at fc cycles a sample: the one tau samples from the middle of a
// kernel that reaches `half` samples either side.
double tap(double tau, double half, double fc, double beta) {
  const double r = tau / half;
  return 2 * fc * sinc(2 * fc * tau) * bessel_i0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / bessel_i0(beta);
}

// n taps as floats, scaled to add up to 1 (a gain of 1 at 0).
void normalised(const double *v, float *h, int n) {
  double sum = 0;
  for (int i = 0; i < n; i++) sum += v[i];
  for (int i = 0; i < n; i++) h[i] = static_cast<float>(v[i] / sum);
}

// The gain of n taps at w rad a sample.
double gain_at(const float *h, int n, double w) {
  std::complex<double> g{};
  for (int t = 0; t < n; t++) g += static_cast<double>(h[t]) * std::polar(1.0, -w * t);
  return std::abs(g);
}

// An odd-length low-pass of such taps.
void lowpass(float *h, int taps, double fc, double beta = 5.0) {
  double v[64];
  for (int i = 0; i < taps; i++) v[i] = tap(i - taps / 2, taps / 2, fc, beta);
  normalised(v, h, taps);
}

// p[0 .. n) with its ends held for k entries either side: p has that much room before and after it
inline void hold_ends(float *p, int n, int k) {
  const float first = p[0], last = p[n - 1];
  for (int i = 0; i < k; i++) p[-1 - i] = first, p[n + i] = last;
}

// ... a copy of in[0 .. n) with them, into pad (n + 2 k): pad + k is in[0]
inline void held(const float *in, float *pad, int n, int k) {
  std::memcpy(pad + k, in, static_cast<size_t>(n) * sizeof(float));
  hold_ends(pad + k, n, k);
}

// out[x] = sum of h[t] in[x + t - TAPS / 2], x in [0, n), n a multiple of 4: in has TAPS / 2 entries before in[0]
// and after in[n - 1]. h is the same from either end, so each pair of taps is one product.
template <int TAPS> inline void fir(const float *in, float *out, const float *h, int n) {
  constexpr int k = TAPS / 2;
  v4f hv[k + 1];
  for (int t = 0; t <= k; t++) hv[t] = all4(h[t]);
  // Eight outputs a pass: the second four's entries are the first four's, four further on, so all but four of
  // them are read once for both.
  int x = 0;
  for (; x + 8 <= n; x += 8) {
    v4f a = hv[k] * load4(in + x), b = hv[k] * load4(in + x + 4);
    for (int t = 0; t < k; t++) {
      a += hv[t] * (load4(in + x - k + t) + load4(in + x + k - t));
      b += hv[t] * (load4(in + x + 4 - k + t) + load4(in + x + 4 + k - t));
    }
    store4(out + x, a);
    store4(out + x + 4, b);
  }
  for (; x < n; x += 4) {
    v4f acc = hv[k] * load4(in + x);
    for (int t = 0; t < k; t++) acc += hv[t] * (load4(in + x - k + t) + load4(in + x + k - t));
    store4(out + x, acc);
  }
}

// A pass over n entries of some rows (n a multiple of 4), four at a time: get(x) works out what belongs at x ..
// x + 3 and put(x, .) stores it. Two fours a pass, both worked out before either is stored, so that the compiler
// takes them side by side (each step for the one and then for the other, their loads and stores in pairs). A
// four's steps hang on one another from its loads to its stores, and a phone's core gets through two such chains
// side by side sooner than through one and then the other: the comb's pass is 173 instructions for 8 pixels on
// arm64 so, where one four a pass is 80, and with the other passes written so the decoder takes 2 % less time on
// an LG G7.
template <typename G, typename P> inline void by_fours(int n, G get, P put) {
  int x = 0;
  for (; x + 8 <= n; x += 8) {
    const auto a = get(x), b = get(x + 4);
    put(x, a);
    put(x + 4, b);
  }
  for (; x < n; x += 4) put(x, get(x));
}

// A row of w pixels: px(x) gives pixels x .. x + 3 (for the last ones it may read up to three past the row's end,
// which are not stored).
template <typename F> inline void fill_row(uint32_t *row, int w, F px) {
  by_fours(w & ~3, px, [&](int x, v4u p) { store_lanes(row + x, p, 4); });
  if (w & 3) store_lanes(row + (w & ~3), px(w & ~3), w & 3);
}

}  // namespace

LineSeparator::LineSeparator(double fs, int width, const FilterColour &filter)
    : _fs(fs), _w(width), _n((kPre + width + kPost + 3) & ~3), _filter(filter) {}

void LineSeparator::set_std(const VideoStd &s) {
  const double us = _fs * 1e-6;
  _pal = &s == &kPal;
  _lag = _pal ? 2 : 1;
  _a0 = (s.window.start_us - kLateUs) * us;
  _step = s.window.width_us * us / _w;
  _wsc = 2 * M_PI * s.fsc / _fs;
  const double fg = _fs / _step;  // the grid's rate
  // the burst (5.3 to 7.8 us after the sync's edge), less what the colour low-pass takes to settle at its ends
  _b0 = kPre + static_cast<int>(std::lround((5.8 + kLateUs - s.window.start_us) / s.window.width_us * _w));
  _b1 = kPre + static_cast<int>(std::lround((7.4 + kLateUs - s.window.start_us) / s.window.width_us * _w));
  // The resampler: a low-pass with its edge at kEdgeMhz (the grid's Nyquist is 6.8: what lies above would fold back
  // into the picture, and an FM signal's noise is strongest there), for each of kPhases + 1 points between two
  // samples. And how much of the subcarrier it keeps, the mean over those points (flat across them): 0.92 of PAL's,
  // its edge not far above; 0.997 of NTSC's.
  const double fc = kEdgeMhz * 1e6 / _fs, half = kTaps / 2;
  _h.resize(kPhases + 1);
  double kept = 0;
  for (int ph = 0; ph <= kPhases; ph++) {
    double v[kTaps];
    for (int t = 0; t < kTaps; t++) v[t] = tap(t - (half - 1) - static_cast<double>(ph) / kPhases, half, fc, 6.0);
    float *h = _h[ph].data();
    normalised(v, h, kTaps);
    kept += gain_at(h, kTaps, _wsc);
  }
  _kept = static_cast<float>(kept / (kPhases + 1));
  _ec.resize(_n);
  _es.resize(_n);
  for (int x = 0; x < _n; x++) {
    const double a = _wsc * _step * x;
    _ec[x] = static_cast<float>(std::cos(a));
    _es[x] = static_cast<float>(std::sin(a));
  }
  lowpass(_hc, kCT, 1.3e6 / fg);  // colour: the U / V bandwidth
  lowpass(_hy, kYT, 1.0e6 / fg);  // brightness below the colour band, line against line
  lowpass(_h3, kLT, 3.0e6 / fg);  // a line without colour: the notch chain's 3 MHz
  const size_t padded = static_cast<size_t>(_n + 2 * kPad), calm_room = 4;  // (calm_colour reads a little past)
  for (auto *a : {&_yr, &_mr, &_mi, &_y}) a->assign(padded, 0.f);
  for (auto *a : {&_su, &_sv}) a->assign(padded + calm_room, 0.f);
  for (auto *a : {&_u, &_v, &_cu, &_cv, &_pu, &_pv}) a->assign(_n, 0.f);
  _in.assign(static_cast<size_t>(_n * _step) + 4 * kTaps, 0.f);
  for (Line &l : _line) {
    l.s.assign(padded, 0.f);
    for (auto *a : {&l.qr, &l.qi, &l.yl}) a->assign(_n, 0.f);
  }
  forget();
  // (the roll-off's kernel is in pixels of this grid)
  _roll = false;
  set_luma_mhz(_roll_mhz);
}

void LineSeparator::set_luma_mhz(float mhz) {
  // (a new kernel only once it has moved a tenth of a MHz: the noise reading wanders a little all the time)
  if (mhz > 0 && _roll && std::fabs(mhz - _roll_mhz) < 0.1f) return;
  _roll = mhz > 0;
  _roll_mhz = mhz;
  if (_roll) lowpass(_hl, kLT, mhz * 1e6 / (_fs / _step));
}

void LineSeparator::forget() {
  for (Line &l : _line) {
    l.at = Place{};
    l.have = l.col = false;
  }
  _drawn = {};
}

// The oldest of the lines kept makes room for the one that has ended, at `at`: nothing of it yet.
LineSeparator::Line &LineSeparator::next(Place at) {
  _last = (_last + 1) % kKept;
  Line &l = _line[_last];
  l.at = at;
  l.have = l.col = false;
  return l;
}

void LineSeparator::pass(Place at) { next(at); }

std::optional<Burst> LineSeparator::take(const SampleRings &R, double ls, Place at, float sign, LevelPair lv) {
  Line &l = next(at);
  // (The levels are the signal's the right way up, sync_levels.h. In the stream an upside-down signal's blanking,
  // its sync at the high-frequency end, is at minus the level: taken against the level itself its picture came out
  // darker by twice that, most of it black.)
  l.depth = lv.blank - lv.tip;
  l.sign = sign;
  l.blank = sign * lv.blank;
  const int n = _n;
  const double base = ls + _a0 - kPre * _step;  // the line's first sample
  const int64_t first = static_cast<int64_t>(std::floor(base)) - (kTaps / 2 - 1);
  const int64_t last = static_cast<int64_t>(std::floor(base + (n - 1) * _step)) + kTaps / 2 + 1;
  if (first < 0 || !R.has(first, last) || l.depth <= 0) return std::nullopt;
  // the ring's stretch in one piece: as it lies in the ring, or a copy of it where it runs over the ring's end
  const size_t span = static_cast<size_t>(last - first + 1), from = static_cast<size_t>(first) & SampleRings::mask;
  const float *in = R.luma.data() + from;
  if (from + span > SampleRings::kSize) {
    if (_in.size() < span) _in.resize(span);
    R.read(first, _in.data(), span);
    in = _in.data();
  }
  onto_grid(l, in, base, first);
  // Whole, the colour band and the brightness below it are for the comb, which a line that is drawn grey never
  // comes to: of such a line only the burst is read. Whether a line is in colour the burst lock says once it has
  // that burst (refer). So a line after one in colour gets them whole here, and a line after one that was not gets
  // its colour band over the burst and no more (and of the mix what the low-pass reaches from there): refer()
  // makes the rest for the few of those that are in colour after all. (A grey picture then takes a fifth less of
  // the decoder's time, measured on an LG G7.)
  if (_was_col) {
    bands(l);
  } else {
    const int x0 = std::max(_b0, 0) & ~3, x1 = std::min((_b1 + 3) & ~3, n), reach = (kCT / 2 + 3) & ~3;
    mix(l, std::max(x0 - reach, 0), std::min(x1 + reach, n));
    fir<kCT>(_mr.data() + kPad + x0, l.qr.data() + x0, _hc, x1 - x0);
    fir<kCT>(_mi.data() + kPad + x0, l.qi.data() + x0, _hc, x1 - x0);
  }
  l.ph0 = std::remainder(_wsc * base, 2 * M_PI);
  l.have = true;
  return burst_of(l);
}

// The line against the subcarrier, pixels [x0, x1) of it (multiples of 4), into _mr and _mi: low-passed, that is
// the colour band at baseband. The rows' ends are held for the low-pass (an end the stretch does not reach holds
// what it had, which a low-pass kept to the stretch does not come to).
void LineSeparator::mix(const Line &l, int x0, int x1) {
  const float *s = l.s.data() + kPad + x0, *ec = _ec.data() + x0, *es = _es.data() + x0;
  float *mr = _mr.data() + kPad, *mi = _mi.data() + kPad;
  by_fours(
      x1 - x0,
      [&](int x) {
        const v4f sv = load4(s + x);
        return std::array<v4f, 2>{sv * load4(ec + x), -sv * load4(es + x)};
      },
      [&](int x, const std::array<v4f, 2> &m) {
        store4(mr + x0 + x, m[0]);
        store4(mi + x0 + x, m[1]);
      });
  hold_ends(mr, _n, kPad);
  hold_ends(mi, _n, kPad);
}

// The line's colour band at baseband, whole, and its brightness below the colour band.
void LineSeparator::bands(Line &l) {
  const int n = _n;
  mix(l, 0, n);
  fir<kCT>(_mr.data() + kPad, l.qr.data(), _hc, n);
  fir<kCT>(_mi.data() + kPad, l.qi.data(), _hc, n);
  fir<kYT>(l.s.data() + kPad, l.yl.data(), _hy, n);
}

// The stream's samples at `in` (from its sample `first` on) onto the pixel grid, 0 at blanking and 1 at white: each
// pixel kTaps of the stream's samples round it, by the weights for where between two samples it falls. The row's
// ends are held, for the filters that read it in place (bands, grey).
void LineSeparator::onto_grid(Line &l, const float *in0, double base, int64_t first) {
  const float kn = l.sign / (2.5f * l.depth), off = l.blank;
  float *s = l.s.data() + kPad;
  const std::array<float, kTaps> *tab = _h.data();
  const int n = _n;
  // Where two pixels (x: their numbers) are in the stream: the entry of `in` each one's taps begin at, and which
  // of the kPhases + 1 sets of taps is for where between two samples it falls. (off0: the stream sample that is
  // in[0], and the taps before a point.)
  const v2d basev = {base, base}, stepv = {_step, _step};
  const v2l off0 = {first + (kTaps / 2 - 1), first + (kTaps / 2 - 1)};
  struct Places {
    v2l i, ph;
  };
  const auto places = [&](v2d x) __attribute__((always_inline)) {
    const v2d p = basev + x * stepv;
    const v2l i0 = __builtin_convertvector(p, v2l);
    const v2d between = p - __builtin_convertvector(i0, v2d);
    return Places{i0 - off0, __builtin_convertvector(between * static_cast<double>(kPhases) + 0.5, v2l)};
  };
  // a pixel's kTaps products, added up to four
  const auto point = [&](int64_t i, int64_t ph) __attribute__((always_inline)) {
    const float *h = tab[ph].data(), *in = in0 + i;
    return load4(h) * load4(in) + load4(h + 4) * load4(in + 4) + load4(h + 8) * load4(in + 8) + load4(h + 12) * load4(in + 12);
  };
  // A pixel is its four sums added up as (a[0] + a[1]) + (a[2] + a[3]): of two pixels at once that is their
  // neighbouring lanes added, and of the two results theirs again.
  const auto pairs = [](v4f a, v4f b) __attribute__((always_inline)) {
    return __builtin_shufflevector(a, b, 0, 2, 4, 6) + __builtin_shufflevector(a, b, 1, 3, 5, 7);
  };
  const v4f offv = all4(off), knv = all4(kn);
  // Eight pixels a pass where the line has them, x .. x + 7 as four pairs (xa .. xd), and four a pass for what is
  // left (n is a multiple of 4). (One pixel a pass, its place worked out by itself and its sums added one after the
  // other, was 33 instructions a pixel on arm64 where four a pass are 21, and an eighth of the decoder's time on an
  // LG G7. Eight a pass are 22 a pixel and take 2 % less of the decoder's time than four there: a pixel's steps
  // hang on one another from its place to its sum, and the phone's core gets through eight such chains side by
  // side sooner than through four and then four.)
  v2d xa = {0, 1}, xb = {2, 3}, xc = {4, 5}, xd = {6, 7};
  int x = 0;
  for (; x + 8 <= n; x += 8, xa += 8.0, xb += 8.0, xc += 8.0, xd += 8.0) {
    const Places a = places(xa), b = places(xb), c = places(xc), d = places(xd);
    const v4f a0 = point(a.i[0], a.ph[0]), a1 = point(a.i[1], a.ph[1]);
    const v4f a2 = point(b.i[0], b.ph[0]), a3 = point(b.i[1], b.ph[1]);
    const v4f a4 = point(c.i[0], c.ph[0]), a5 = point(c.i[1], c.ph[1]);
    const v4f a6 = point(d.i[0], d.ph[0]), a7 = point(d.i[1], d.ph[1]);
    store4(s + x, (pairs(pairs(a0, a1), pairs(a2, a3)) - offv) * knv);
    store4(s + x + 4, (pairs(pairs(a4, a5), pairs(a6, a7)) - offv) * knv);
  }
  for (; x < n; x += 4, xa += 4.0, xb += 4.0) {
    const Places a = places(xa), b = places(xb);
    const v4f a0 = point(a.i[0], a.ph[0]), a1 = point(a.i[1], a.ph[1]);
    const v4f a2 = point(b.i[0], b.ph[0]), a3 = point(b.i[1], b.ph[1]);
    store4(s + x, (pairs(pairs(a0, a1), pairs(a2, a3)) - offv) * knv);
  }
  hold_ends(s, n, kPad);
}

// The line's burst as the burst lock takes it: against an oscillator whose phase is 0 at sample 0 of the stream
// (the line's own starts at ph0), in MHz, at its size in the signal (Burst): the resampler kept _kept of it.
Burst LineSeparator::burst_of(const Line &l) const {
  float br = 0, bi = 0;
  const float *qr = l.qr.data(), *qi = l.qi.data();
  for (int x = _b0; x < _b1; x++) br += qr[x], bi += qi[x];
  const float cnt = static_cast<float>(_b1 - _b0);
  br /= cnt, bi /= cnt;
  float var = 0;
  for (int x = _b0; x < _b1; x++) var += (qr[x] - br) * (qr[x] - br) + (qi[x] - bi) * (qi[x] - bi);
  const float c = static_cast<float>(std::cos(l.ph0)), sn = static_cast<float>(std::sin(l.ph0));
  const float mhz = 2.5f * l.depth / _kept;
  return Burst{std::complex<float>(br * c + bi * sn, bi * c - br * sn) * mhz, var / cnt * mhz * mhz};
}

void LineSeparator::refer(const LineColour &c) {
  Line &l = _line[_last];
  l.col = c.on && l.have;
  l.calm = c.calm;
  const double a = -(l.ph0 + c.phase);
  l.rr = static_cast<float>(std::cos(a));
  l.ri = static_cast<float>(std::sin(a));
  l.vr = c.v_switched ? -l.ri : l.ri;  // (a line whose V is switched is mirrored back with the turn: Line)
  l.vi = c.v_switched ? -l.rr : l.rr;
  // (the burst's size is the signal's, in MHz; the line is in black to white, and its colour, as the burst was, is
  // what the resampler kept)
  l.k_uv = 0.215f * 2.5f * l.depth / std::max(_kept * c.size, 1e-6f);
  const bool whole = _was_col;  // (as take() found it for this line)
  _was_col = l.col;
  if (!l.col) return;
  if (!whole) bands(l);  // (take() made the burst alone)
  const v4f rr = all4(l.rr), ri = all4(l.ri), vr = all4(l.vr), vi = all4(l.vi);
  float *qr = l.qr.data(), *qi = l.qi.data();
  const int n = _n;
  by_fours(
      n,
      [&](int x) {
        const v4f r = load4(qr + x), i = load4(qi + x);
        return std::array<v4f, 2>{r * rr - i * ri, r * vr + i * vi};
      },
      [&](int x, const std::array<v4f, 2> &q) {
        store4(qr + x, q[0]);
        store4(qi + x, q[1]);
      });
}

bool LineSeparator::draw(uint32_t *row) {
  const Line &cur = back(0), &mid = back(_lag), &up = back(2 * _lag);
  if (mid.at.field != cur.at.field || mid.at.k != cur.at.k - _lag) return false;
  // (what runs on from the row above, if that is the row drawn last: PAL's mean if it was in colour too, calm
  // colour if its colour was calm too)
  const bool calm = mid.col && mid.calm.share > 0;
  const bool below = mid.at.field == _drawn.field && mid.at.k == _drawn.k + 1;
  const bool above_col = below && mid.col && _drawn.col, runs_on = below && calm && _drawn.calm;
  _drawn = {mid.at.field, mid.at.k, mid.col, calm};
  if (!mid.have) {
    std::fill(row, row + _w, 0xff000000u);
  } else if (!mid.col) {
    grey(row, mid);
  } else {
    // A line to comb with: in colour as this one is, in row k of its field, on the same side of any jump in the
    // stream. (One whose own burst was off still counts: the reference is the lock's, smoothed over lines.)
    const auto beside = [&](const Line &x, int64_t k) {
      return x.col && x.at.field == mid.at.field && x.at.k == k && x.at.epoch == mid.at.epoch ? &x : nullptr;
    };
    separate(beside(up, mid.at.k - _lag), mid, beside(cur, mid.at.k + _lag));
    if (_pal) mean_with_above(above_col);
    if (calm) calm_colour(mid, runs_on);
    if (_filter.on()) size_by_brightness(mid);
    paint(row, rolled_off(), mid.k_uv);
  }
  return true;
}

// A line without colour: through 3 MHz, grey.
void LineSeparator::grey(uint32_t *row, const Line &l) {
  float *y = _y.data() + kPad;
  fir<kLT>(l.s.data() + kPad, y, _h3, _n);
  fill_row(row, _w, [&](int x) { return grey_px(load4(y + kPre + x)); });
}

// The 3-line comb: mid with up and dn where they are given (the lines lag() rows above and below it). Its brightness
// into _y, and its colour, on the reference, into _u and _v.
void LineSeparator::separate(const Line *up, const Line &mid, const Line *dn) {
  const float *s = mid.s.data() + kPad, *qr = mid.qr.data(), *qi = mid.qi.data(), *yl = mid.yl.data();
  // (a neighbour that is not there: the line itself, at no weight)
  const float *uyl = up ? up->yl.data() : yl, *uqr = up ? up->qr.data() : qr, *uqi = up ? up->qi.data() : qi;
  const float *dyl = dn ? dn->yl.data() : yl, *dqr = dn ? dn->qr.data() : qr, *dqi = dn ? dn->qi.data() : qi;
  const v4f gu = all4(up ? 1.f : 0.f), gd = all4(dn ? 1.f : 0.f), none = all4(kNone), inv = all4(1.f / (kNone - kFull));
  const v4f zero = all4(0.f), one = all4(1.f), half = all4(0.5f), two = all4(2.f), tiny = all4(1e-12f);
  const v4f near2 = all4(kNear * kNear);
  const v4f rr = all4(mid.rr), ri = all4(mid.ri), vr = all4(mid.vr), vi = all4(mid.vi);
  const float *ec = _ec.data(), *es = _es.data();
  float *y = _y.data() + kPad, *u = _u.data(), *v = _v.data();
  const bool calm = mid.calm.share > 0;
  const int n = _n;
  // four pixels from x on: their brightness, and their colour on the reference
  const auto four = [&](int x) {
    const v4f l = load4(yl + x), cr = load4(qr + x), ci = load4(qi + x);
    // each neighbour as far as its brightness below the colour band matches the line's
    const v4f wu = gu * vmin(vmax((none - vabs(l - load4(uyl + x))) * inv, zero), one);
    const v4f wd = gd * vmin(vmax((none - vabs(l - load4(dyl + x))) * inv, zero), one);
    const v4f m = vmax(wu, wd);
    // ... and of the two, more of the one whose colour band is nearer to this line's the same way round (the same
    // colour) or the other way round (the same brightness detail). Where the colour changes from one line to the
    // next and the brightness does not, that is the neighbour on this line's side of the change: the other one's
    // colour would leave a row of dots in the brightness. (kNear: within that of each other they count alike.)
    const v4f ur = load4(uqr + x), ui = load4(uqi + x), dr = load4(dqr + x), di = load4(dqi + x);
    const v4f eu = vmin((cr - ur) * (cr - ur) + (ci - ui) * (ci - ui), (cr + ur) * (cr + ur) + (ci + ui) * (ci + ui));
    const v4f ed = vmin((cr - dr) * (cr - dr) + (ci - di) * (ci - di), (cr + dr) * (cr + dr) + (ci + di) * (ci + di));
    const v4f pu = wu * (ed + near2), pd = wd * (eu + near2), ws = one / vmax(pu + pd, tiny);
    const v4f nr = (pu * ur + pd * dr) * ws, ni = (pu * ui + pd * di) * ws;
    const v4f hr = cr - half * m * (cr - nr), hi = ci - half * m * (ci - ni);
    // brightness: the line less that colour put back on the subcarrier (turned off the reference again first)
    const v4f ar = hi * vr + hr * rr, ai = hi * vi - hr * ri;
    const v4f yv = load4(s + x) - two * (ar * load4(ec + x) - ai * load4(es + x));
    // colour, faded where neither neighbour matches (a calm line's is not: it is smoothed, calm_colour)
    const v4f g = calm ? one : m;
    return std::array<v4f, 3>{yv, hr * g, hi * g};
  };
  by_fours(n, four, [&](int x, const std::array<v4f, 3> &p) {
    store4(y + x, p[0]);
    store4(u + x, p[1]);
    store4(v + x, p[2]);
  });
}

// PAL: the colour drawn (_u, _v) is the mean of this line's and the line above's. V is switched on one of the two,
// so an error of hue turns their colours opposite ways and falls out of the mean (a little saturation with it).
// there: the line above is at hand (the row drawn last, in colour); else this line's colour is drawn as it is.
void LineSeparator::mean_with_above(bool there) {
  float *u = _u.data(), *v = _v.data(), *pu = _pu.data(), *pv = _pv.data();
  const v4f share = all4(there ? 0.5f : 0.f);
  const int n = _n;
  by_fours(
      n,
      [&](int x) {
        const v4f nu = load4(u + x), nv = load4(v + x);
        return std::array<v4f, 4>{nu + share * (load4(pu + x) - nu), nv + share * (load4(pv + x) - nv), nu, nv};
      },
      [&](int x, const std::array<v4f, 4> &c) {
        store4(u + x, c[0]);
        store4(v + x, c[1]);
        store4(pu + x, c[2]);
        store4(pv + x, c[3]);
      });
}

// A noisy signal's colour: _u and _v become the mean over some pixels either side, and of that only the line's share
// (Calm) is this line's, the rest what the rows above had. runs_on: there are such rows (else this row starts over).
void LineSeparator::calm_colour(const Line &l, bool runs_on) {
  const int n = _n, hw = std::min(l.calm.cells * kCalmCell + kCalmCell / 2, kPad);  // (cells, in pixels)
  float *u = _u.data(), *v = _v.data(), *pu = _su.data(), *pv = _sv.data();
  held(u, pu, n, kPad);
  held(v, pv, n, kPad);
  const float k = 1.f / (2 * hw + 1), share = runs_on ? l.calm.share : 1.f;
  float au = 0, av = 0;
  for (int i = kPad - hw; i <= kPad + hw; i++) au += pu[i], av += pv[i];  // pixels -hw .. hw of x = 0
  float *cu = _cu.data(), *cv = _cv.data();
  // The sums run on along the row: a pixel's is the one before's and the difference of the entry that comes in at
  // the far end and the one that goes out at the near end. Only that is carried from pixel to pixel, so four pixels
  // a pass: the four differences at once, the four sums by them one after the other, and the rest at once again.
  // (The last pixel's difference reads one entry past the padded row. The row has it, calm_room, and it goes
  // nowhere.)
  const float *in_u = pu + kPad + hw + 1, *out_u = pu + kPad - hw, *in_v = pv + kPad + hw + 1, *out_v = pv + kPad - hw;
  const v4f kv = all4(k), sh = all4(share);
  for (int x = 0; x < n; x += 4) {
    const v4f du = load4(in_u + x) - load4(out_u + x), dv = load4(in_v + x) - load4(out_v + x);
    const float u1 = au + du[0], u2 = u1 + du[1], u3 = u2 + du[2];
    const float v1 = av + dv[0], v2 = v1 + dv[1], v3 = v2 + dv[2];
    const v4f su = {au, u1, u2, u3}, sv = {av, v1, v2, v3};
    au = u3 + du[3], av = v3 + dv[3];
    const v4f ou = load4(cu + x), ov = load4(cv + x);
    const v4f nu = ou + sh * (su * kv - ou), nv = ov + sh * (sv * kv - ov);
    store4(cu + x, nu);
    store4(cv + x, nv);
    store4(u + x, nu);
    store4(v + x, nv);
  }
}

// Behind the channel filter: the picture's colour in _u and _v sized for the brightness it lies on, a stretch at a
// time, as filter_colour.h has it. Of the burst, which k_uv goes by, the filter let through what it lets through of
// a colour at blanking; of a stretch's colour, what it lets through at the stretch's brightness: the line's below
// the colour band, its mean over the stretch, in MHz the way the stream had it (the line is 0 at blanking and 1
// at white, the right way up). What calm_colour keeps for the rows below is the colour as the filter left it.
void LineSeparator::size_by_brightness(const Line &l) {
  constexpr int kStretch = FilterColour::kStretch;
  const float white = 2.5f * l.depth * l.sign, blank = l.blank;
  const float k = 1 / _filter.gain(blank);
  const float *yl = l.yl.data() + kPre;
  float *u = _u.data() + kPre, *v = _v.data() + kPre;
  for (int x = 0; x < _w; x += kStretch) {
    v4f sum = load4(yl + x);
    for (int i = 4; i < kStretch; i += 4) sum += load4(yl + x + i);
    const float y = ((sum[0] + sum[1]) + (sum[2] + sum[3])) * (1.f / kStretch);
    const v4f size = all4(k * _filter.gain(blank + y * white));
    for (int i = 0; i < kStretch; i += 4) {
      store4(u + x + i, load4(u + x + i) * size);
      store4(v + x + i, load4(v + x + i) * size);
    }
  }
}

// The brightness separate() left, rolled off by how clean the sync reads (sync_snr): where it then is.
const float *LineSeparator::rolled_off() {
  float *y = _y.data() + kPad;
  if (!_roll) return y;
  hold_ends(y, _n, kPad);
  fir<kLT>(y, _yr.data(), _hl, _n);
  return _yr.data();
}

// The picture's pixels: brightness y, and the colour in _u and _v by k_uv.
void LineSeparator::paint(uint32_t *row, const float *y, float k_uv) {
  const v4f k = all4(-k_uv);
  const float *yp = y + kPre, *up = _u.data() + kPre, *vp = _v.data() + kPre;
  fill_row(row, _w, [&](int x) { return yuv_px(load4(yp + x), load4(up + x) * k, load4(vp + x) * k); });
}

}  // namespace kp
